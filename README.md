# Camera Ground Footprint Calculator (C++)

A lightweight C++ implementation for estimating the ground footprint of an aerial camera using platform position, attitude, altitude, and camera field of view (FOV).

The library projects the camera corner rays onto the ground plane and returns the geographic coordinates of the four footprint corners.

---

## Background

This project is based on the camera footprint projection method originally developed by **Milan Zelenka**.

Original Java implementation:

* https://github.com/zelenmi6/thesis/blob/master/src/geometry/CameraCalculator.java

Referenced in:

* https://stackoverflow.com/questions/38099915/calculating-coordinates-of-an-oblique-aerial-image

A Python port of the original implementation was later published by **Luigi Pirelli**:

* https://gist.github.com/luipir/dc33864b53cf6634f9cdd2bce712d3d9

This repository provides a modern C++ implementation of the same approach.

---

## How It Works

Given:

* Camera latitude, longitude, and altitude
* Camera orientation (roll, pitch, yaw or quaternion)
* Horizontal and vertical camera FOV

the algorithm:

1. Generates the four corner rays of the camera frustum.
2. Rotates the rays according to camera attitude.
3. Intersects each ray with the ground plane.
4. Converts the resulting coordinates from ENU to ECEF and finally to geodetic coordinates (LLA).

The resulting four points define the camera footprint on the ground.

---

## Output

The library returns the four ground footprint corners in geographic coordinates:

```text
Corner 1: latitude longitude altitude
Corner 2: latitude longitude altitude
Corner 3: latitude longitude altitude
Corner 4: latitude longitude altitude
```

---

## Validation Using Real UAV Data

The implementation was validated using imagery from the MARS UAV dataset.

Dataset:

https://mars.hku.hk/dataset.html


### Camera Frame

The image below shows the original UAV camera frame used for validation.

<p align="center">
  <img src="docs/camera_frame.png" width="700">
</p>

### Estimated Ground Footprint

Using the UAV position, altitude, attitude, and camera FOV, the algorithm computes the four ground footprint corners.

The resulting footprint is visualized below on satellite imagery. Blue markers indicate the estimated footprint corners returned by the algorithm.

<p align="center">
  <img src="docs/validation_result.png" width="700">
</p>


---

## Acknowledgements

This project would not exist without the work of:

### Milan Zelenka

Original camera footprint projection algorithm:

* https://stackoverflow.com/users/6528363/milan-zelenka
* https://github.com/zelenmi6/thesis/blob/master/src/geometry/CameraCalculator.java

### Luigi Pirelli

Python port and adaptation:

* https://gist.github.com/luipir/dc33864b53cf6634f9cdd2bce712d3d9

The current repository reimplements the approach in C++ and validates the results using real UAV imagery.

---

## License

Please refer to the original projects for their respective licensing information and attribution requirements.
