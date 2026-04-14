Completed:
- Scene file parsing for all required directives in the posted testcase format.
- Backward ray tracing from a fixed camera at the origin looking down the negative z-axis.
- Ray/object intersection against transformed spheres represented as ellipsoids.
- Correct normal transformation using the inverse-transpose matrix for non-uniform scaling.
- Ambient, diffuse, and specular local illumination.
- Shadow rays with a small epsilon offset to avoid self-intersections.
- Recursive mirror reflections with a maximum depth of 3 spawned reflection rays.
- PPM image output using the provided helper function.

Not completed:
- Refraction rays, acceleration structures.

Build:
- Run `make`

Run:
- `./RayTracer.exe Assignment3-Tests-and-Keys/testSample.txt`

Notes:
- The project writes binary PPM output (`P6`) to match the Netpbm minimal subset cleanly.
- The executable name is `RayTracer.exe` as required.
