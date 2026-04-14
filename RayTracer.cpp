#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

void invert_matrix(double A[4][4], double Ainv[4][4]);
void save_imageP6(int Width, int Height, char* fname, unsigned char* pixels);

namespace {

constexpr double kEpsilon = 1e-6;
constexpr int kMaxReflectionDepth = 3;

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;

  Vec3 operator+(const Vec3& other) const { return {x + other.x, y + other.y, z + other.z}; }
  Vec3 operator-(const Vec3& other) const { return {x - other.x, y - other.y, z - other.z}; }
  Vec3 operator*(double scalar) const { return {x * scalar, y * scalar, z * scalar}; }
  Vec3 operator/(double scalar) const { return {x / scalar, y / scalar, z / scalar}; }
  Vec3 operator*(const Vec3& other) const { return {x * other.x, y * other.y, z * other.z}; }
  Vec3& operator+=(const Vec3& other) {
    x += other.x;
    y += other.y;
    z += other.z;
    return *this;
  }
};

Vec3 operator*(double scalar, const Vec3& value) { return value * scalar; }

double Dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

double Length(const Vec3& value) { return std::sqrt(Dot(value, value)); }

Vec3 Normalize(const Vec3& value) {
  const double length = Length(value);
  if (length <= kEpsilon) {
    return {};
  }
  return value / length;
}

Vec3 Clamp01(const Vec3& value) {
  return {std::clamp(value.x, 0.0, 1.0), std::clamp(value.y, 0.0, 1.0), std::clamp(value.z, 0.0, 1.0)};
}

struct Ray {
  Vec3 origin;
  Vec3 direction;
};

struct Sphere {
  std::string name;
  Vec3 position;
  Vec3 scale;
  Vec3 color;
  double ka = 0.0;  // ambient
  double kd = 0.0;  // diffuse
  double ks = 0.0;  // specular
  double kr = 0.0;  // reflectivity
  int specularExponent = 1;
  double transform[4][4] = {};
  double inverseTransform[4][4] = {};
  double inverseTranspose[4][4] = {};  // used to correctly transform normals
};

struct Light {
  std::string name;
  Vec3 position;
  Vec3 intensity;
};

struct Scene {
  double nearPlane = 1.0;
  double left = -1.0;
  double right = 1.0;
  double bottom = -1.0;
  double top = 1.0;
  int width = 0;
  int height = 0;
  Vec3 background;
  Vec3 ambient;
  std::string outputName;
  std::vector<Sphere> spheres;
  std::vector<Light> lights;
};

struct HitOrNah {
  bool hit = false;
  double t = std::numeric_limits<double>::infinity();
  Vec3 point;
  Vec3 normal;
  const Sphere* sphere = nullptr;
};

void SetIdentity(double matrix[4][4]) {
  for (int row = 0; row < 4; ++row) {
    for (int column = 0; column < 4; ++column) {
      matrix[row][column] = row == column ? 1.0 : 0.0;
    }
  }
}

void Transpose(const double input[4][4], double output[4][4]) {
  for (int row = 0; row < 4; ++row) {
    for (int column = 0; column < 4; ++column) {
      output[row][column] = input[column][row];
    }
  }
}

Vec3 TransformPoint(const double matrix[4][4], const Vec3& point) {
  const double x = matrix[0][0] * point.x + matrix[0][1] * point.y + matrix[0][2] * point.z + matrix[0][3];
  const double y = matrix[1][0] * point.x + matrix[1][1] * point.y + matrix[1][2] * point.z + matrix[1][3];
  const double z = matrix[2][0] * point.x + matrix[2][1] * point.y + matrix[2][2] * point.z + matrix[2][3];
  const double w = matrix[3][0] * point.x + matrix[3][1] * point.y + matrix[3][2] * point.z + matrix[3][3];
  if (std::abs(w) > kEpsilon && std::abs(w - 1.0) > kEpsilon) {
    return {x / w, y / w, z / w};
  }
  return {x, y, z};
}

Vec3 TransformVector(const double matrix[4][4], const Vec3& vector) {
  return {
      matrix[0][0] * vector.x + matrix[0][1] * vector.y + matrix[0][2] * vector.z,
      matrix[1][0] * vector.x + matrix[1][1] * vector.y + matrix[1][2] * vector.z,
      matrix[2][0] * vector.x + matrix[2][1] * vector.y + matrix[2][2] * vector.z,
  };
}

void InitializeSphereTransforms(Sphere& sphere) {
  // build a scale+translate matrix for this sphere
  SetIdentity(sphere.transform);
  sphere.transform[0][0] = sphere.scale.x;
  sphere.transform[1][1] = sphere.scale.y;
  sphere.transform[2][2] = sphere.scale.z;
  sphere.transform[0][3] = sphere.position.x;
  sphere.transform[1][3] = sphere.position.y;
  sphere.transform[2][3] = sphere.position.z;
  invert_matrix(sphere.transform, sphere.inverseTransform);
  Transpose(sphere.inverseTransform, sphere.inverseTranspose);
}

bool ParseSceneFile(const std::string& path, Scene& scene) {
  std::ifstream input(path);
  if (!input) {
    std::cerr << "Unable to open input file: " << path << '\n';
    return false;
  }

  std::string keyword;
  while (input >> keyword) {
    if (keyword == "NEAR") {
      input >> scene.nearPlane;
    } else if (keyword == "LEFT") {
      input >> scene.left;
    } else if (keyword == "RIGHT") {
      input >> scene.right;
    } else if (keyword == "BOTTOM") {
      input >> scene.bottom;
    } else if (keyword == "TOP") {
      input >> scene.top;
    } else if (keyword == "RES") {
      input >> scene.width >> scene.height;
    } else if (keyword == "SPHERE") {
      Sphere sphere;
      input >> sphere.name >> sphere.position.x >> sphere.position.y >> sphere.position.z >> sphere.scale.x >>
          sphere.scale.y >> sphere.scale.z >> sphere.color.x >> sphere.color.y >> sphere.color.z >> sphere.ka >>
          sphere.kd >> sphere.ks >> sphere.kr >> sphere.specularExponent;
      InitializeSphereTransforms(sphere);
      scene.spheres.push_back(sphere);
    } else if (keyword == "LIGHT") {
      Light light;
      input >> light.name >> light.position.x >> light.position.y >> light.position.z >> light.intensity.x >>
          light.intensity.y >> light.intensity.z;
      scene.lights.push_back(light);
    } else if (keyword == "BACK") {
      input >> scene.background.x >> scene.background.y >> scene.background.z;
    } else if (keyword == "AMBIENT") {
      input >> scene.ambient.x >> scene.ambient.y >> scene.ambient.z;
    } else if (keyword == "OUTPUT") {
      input >> scene.outputName;
    } else {
      std::cerr << "Unexpected token in scene file: " << keyword << '\n';
      return false;
    }

    if (!input.good() && !input.eof()) {
      std::cerr << "Failed while parsing scene file: " << path << '\n';
      return false;
    }
  }

  if (scene.width <= 0 || scene.height <= 0 || scene.outputName.empty()) {
    std::cerr << "Scene file is missing required fields.\n";
    return false;
  }
  return true;
}

bool IntersectSphere(const Ray& ray, const Sphere& sphere, double tMin, double tMax, HitOrNah & hitOrNah ) {
  // transform the ray into the sphere's local space so we can treat it as a unit sphere
  const Vec3 localOrigin = TransformPoint(sphere.inverseTransform, ray.origin);
  const Vec3 localDirection = TransformVector(sphere.inverseTransform, ray.direction);

  // standard quadratic ray-sphere intersection
  const double a = Dot(localDirection, localDirection);
  const double b = 2.0 * Dot(localOrigin, localDirection);
  const double c = Dot(localOrigin, localOrigin) - 1.0;
  const double discriminant = b * b - 4.0 * a * c;

  if (discriminant < 0.0) {
    return false;
  }

  const double sqrtDiscriminant = std::sqrt(std::max(0.0, discriminant));
  const double denominator = 2.0 * a;
  const double t1 = (-b - sqrtDiscriminant) / denominator;
  const double t2 = (-b + sqrtDiscriminant) / denominator;

  // pick the closer hit that's within the valid range (t1 is always the nearer root)
  double chosenT = std::numeric_limits<double>::infinity();
  if (t1 > tMin && t1 < tMax) {
    chosenT = t1;
  }
  if (t2 > tMin && t2 < tMax && t2 < chosenT) {
    chosenT = t2;
  }
  if (!std::isfinite(chosenT)) {
    return false;
  }

  const Vec3 worldPoint = ray.origin + ray.direction * chosenT;
  const Vec3 localPoint = localOrigin + localDirection * chosenT;
  const Vec3 localNormal = Normalize(localPoint);
  Vec3 worldNormal = Normalize(TransformVector(sphere.inverseTranspose, localNormal));
  // flip the normal if we're hitting from inside the sphere
  if (Dot(worldNormal, ray.direction) > 0.0) {
    worldNormal = worldNormal * -1.0;
  }

  hitOrNah.hit = true;
  hitOrNah.t = chosenT;
  hitOrNah.point = worldPoint;
  hitOrNah.normal = worldNormal;
  hitOrNah.sphere = &sphere;
  return true;
}

bool FindClosestHit(const Scene& scene, const Ray& ray, double tMin, double tMax, HitOrNah& closestHit) {
  bool foundHit = false;
  closestHit.t = tMax;

  for (const Sphere& sphere : scene.spheres) {
    HitOrNah candidate;
    if (IntersectSphere(ray, sphere, tMin, closestHit.t, candidate)) {
      closestHit = candidate;
      foundHit = true;
    }
  }

  return foundHit;
}

bool IsShadowed(const Scene& scene, const Vec3& point, const Vec3& lightDirection, double lightDistance) {
  // nudge the origin a tiny bit so the ray doesn't immediately hit the surface it came from
  Ray shadowRay;
  shadowRay.origin = point + lightDirection * kEpsilon;
  shadowRay.direction = lightDirection;

  HitOrNah shadowHit;
  return FindClosestHit(scene, shadowRay, kEpsilon, lightDistance - kEpsilon, shadowHit);
}

Vec3 TraceRay(const Scene& scene, const Ray& ray, int depth, bool useBackgroundOnMiss) {
  HitOrNah hit;
  if (!FindClosestHit(scene, ray, depth == 0 ? 1.0 : kEpsilon, std::numeric_limits<double>::infinity(), hit)) {
    return useBackgroundOnMiss ? scene.background : Vec3{};
  }

  const Sphere& sphere = *hit.sphere;
  // start with ambient so even unlit areas have some base color
  Vec3 color = sphere.ka * (scene.ambient * sphere.color);
  const Vec3 viewDirection = Normalize(ray.direction * -1.0);

  for (const Light& light : scene.lights) {
    const Vec3 toLight = light.position - hit.point;
    const double lightDistance = Length(toLight);
    if (lightDistance <= kEpsilon) {
      continue;
    }

    const Vec3 lightDirection = toLight / lightDistance;
    if (IsShadowed(scene, hit.point, lightDirection, lightDistance)) {
      continue;
    }

    const double nDotL = std::max(0.0, Dot(hit.normal, lightDirection));
    if (nDotL > 0.0) {
      // diffuse (Lambertian)
      color += sphere.kd * nDotL * (light.intensity * sphere.color);

      // specular (Phong)
      const Vec3 reflection = Normalize((2.0 * Dot(hit.normal, lightDirection) * hit.normal) - lightDirection);
      const double rDotV = std::max(0.0, Dot(reflection, viewDirection));
      if (rDotV > 0.0) {
        color += sphere.ks * std::pow(rDotV, static_cast<double>(sphere.specularExponent)) * light.intensity;
      }
    }
  }

  if (sphere.kr > 0.0 && depth < kMaxReflectionDepth) {
    // shoot a reflection ray and add its contribution
    const Vec3 incident = Normalize(ray.direction);
    const Vec3 reflectionDirection = Normalize(incident - 2.0 * Dot(incident, hit.normal) * hit.normal);
    Ray reflectionRay;
    reflectionRay.origin = hit.point + reflectionDirection * kEpsilon;
    reflectionRay.direction = reflectionDirection;
    color += sphere.kr * TraceRay(scene, reflectionRay, depth + 1, false);
  }

  return Clamp01(color);
}

std::vector<unsigned char> RenderScene(const Scene& scene) {
  std::vector<unsigned char> pixels(static_cast<size_t>(scene.width) * static_cast<size_t>(scene.height) * 3U, 0);
  const double pixelWidth = (scene.right - scene.left) / static_cast<double>(scene.width);
  const double pixelHeight = (scene.top - scene.bottom) / static_cast<double>(scene.height);

  size_t pixelIndex = 0;
  for (int row = 0; row < scene.height; ++row) {
    const double y = scene.top - (static_cast<double>(row) + 0.5) * pixelHeight;
    for (int column = 0; column < scene.width; ++column) {
      const double x = scene.left + (static_cast<double>(column) + 0.5) * pixelWidth;
      // ray shoots from the camera origin through the center of each pixel
      Ray primaryRay;
      primaryRay.origin = {0.0, 0.0, 0.0};
      primaryRay.direction = {x, y, -scene.nearPlane};

      const Vec3 color = Clamp01(TraceRay(scene, primaryRay, 0, true));
      pixels[pixelIndex++] = static_cast<unsigned char>(std::round(color.x * 255.0));
      pixels[pixelIndex++] = static_cast<unsigned char>(std::round(color.y * 255.0));
      pixels[pixelIndex++] = static_cast<unsigned char>(std::round(color.z * 255.0));
    }
  }

  return pixels;
}

}  // namespace

int main(int argc, char* argv[]) {
  if (argc != 2) {
    std::cerr << "Usage: RayTracer.exe <scene-file>\n";
    return 1;
  }

  Scene scene;
  if (!ParseSceneFile(argv[1], scene)) {
    return 1;
  }

  std::vector<unsigned char> pixels = RenderScene(scene);

  char outputName[256] = {};
  scene.outputName.copy(outputName, sizeof(outputName) - 1);
  save_imageP6(scene.width, scene.height, outputName, pixels.data());
  return 0;
}
