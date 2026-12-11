### 1.1.20
* the package contains the Linux x64 native library again (1.1.18 and 1.1.19 had none), built without GTK

### 1.1.19
* fixed `refinePnPLM` (and the `...WithRefine LM` solvers): it started from a zero pose instead of the given one

### 1.1.18
* removed unused Aardvark.PixImage.ImageSharp dependency
* updated dependencies and build tooling

### 1.1.17
* workaround for https://stackoverflow.com/questions/78598141/first-stdmutexlock-crashes-in-application-built-with-latest-visual-studio

### 1.1.16
* updated dependencies.

### 1.1.15
* updated dependencies

### 1.1.14
* exposed Detector configurations 

### 1.1.13
* solvePnPRansac params exposed

### 1.1.12
* solvePnPRansac returns inliers

### 1.1.11
* fixed feature descriptors for float/other types

### 1.1.10
* added SQPNP solver kind 

### 1.1.9
* Added SURF, SIFT etc.
* added SolvePnPRansac & Refine

### 1.1.8
* updated Aardvark.Base to 5.2

### 1.1.7
* Aardvark.Build version