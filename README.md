# OCSort C++ Tracker

A C++ implementation of the OCSORT (Observation-Centric SORT) multi-object tracking algorithm, converted from the original Python implementation.

## Overview

OCSORT is a simple online multi-object tracker for object detection. This C++ implementation provides an equivalent functionality to the Python version found in the `oc_sort_backup` folder, with the following key features:

- **Observation-Centric Attention**: Uses observation-centric appearance reasoning for better tracking
- **Velocity Direction Consistency**: Incorporates velocity direction to improve association
- **Multiple Association Metrics**: Supports IoU, GIoU, DIoU, CIoU, and center distance
- **BYTE-style Association**: Optional BYTE association for low-confidence detections
- **Kalman Filter**: Uses Kalman filter for motion prediction

## Project Structure

```
ocsort_cpp_tracker/
├── include/           # Header files
│   ├── OCSort.hpp           # Main tracker class
│   ├── KalmanBoxTracker.hpp # Individual track tracker
│   ├── KalmanFilter.hpp     # Kalman filter implementation
│   ├── Association.hpp      # Association functions
│   ├── Utilities.hpp        # Utility functions
│   └── lapjv.hpp           # Linear assignment solver
├── src/              # Implementation files
│   ├── OCSort.cpp
│   ├── KalmanBoxTracker.cpp
│   ├── KalmanFilter.cpp
│   ├── Association.cpp
│   ├── Utilities.cpp
│   └── lapjv.cpp
├── CMakeLists.txt     # Build configuration
└── README.md         # This file
```

## Dependencies

- **C++14** or higher
- **Eigen3**: Linear algebra library (http://eigen.tuxfamily.org/)
- **CMake**: Build system (version 3.10 or higher)

## Building

### Prerequisites

Install Eigen3:

```bash
# Ubuntu/Debian
sudo apt-get install libeigen3-dev

# macOS
brew install eigen

# Or build from source
git clone https://gitlab.com/libeigen/eigen.git
cd eigen
mkdir build && cd build
cmake ..
sudo make install
```

### Compile

```bash
cd ocsort_cpp_tracker
mkdir build
cd build
cmake ..
make
```

This will build the `libocsort_lib.so` shared library.

## Usage

### Basic Example

```cpp
#include "OCSort.hpp"

int main() {
    // Initialize tracker
    float det_thresh = 0.4f;
    int max_age = 30;
    int min_hits = 3;
    float iou_threshold = 0.3f;
    int delta_t = 3;
    std::string asso_func = "iou";
    float inertia = 0.2f;
    bool use_byte = false;
    
    ocsort::OCSort tracker(det_thresh, max_age, min_hits, 
                           iou_threshold, delta_t, asso_func, 
                           inertia, use_byte);
    
    // For each frame
    for (auto& frame_data : video_frames) {
        // detections: N x 5 matrix [x1, y1, x2, y2, score]
        Eigen::MatrixXf detections = frame_data.detections;
        
        // Image info: [height, width]
        Eigen::Vector2f img_info(frame_data.height, frame_data.width);
        
        // Image size for scaling: [target_height, target_width]
        Eigen::Vector2f img_size(1080.0f, 1920.0f);
        
        // Update tracker
        std::vector<Eigen::RowVectorXf> results = tracker.update(detections, img_info, img_size);
        
        // Process results
        for (const auto& res : results) {
            // res: [x1, y1, x2, y2, track_id]
            float x1 = res(0);
            float y1 = res(1);
            float x2 = res(2);
            float y2 = res(3);
            int track_id = static_cast<int>(res(4));
            
            // Use tracking results...
        }
    }
    
    return 0;
}
```

### Using with Categories (KITTI format)

```cpp
#include "OCSort.hpp"

// Initialize tracker
ocsort::OCSort tracker(0.4f, 30, 3, 0.3f, 3, "iou", 0.2f, false);

// For each frame
for (auto& frame_data : video_frames) {
    // detections: N x 4 matrix [x1, y1, x2, y2]
    Eigen::MatrixXf dets = frame_data.detections;
    
    // categories: N x 1 vector
    Eigen::VectorXi cates = frame_data.categories;
    
    // scores: N x 1 vector
    Eigen::VectorXf scores = frame_data.scores;
    
    // Update tracker
    std::vector<Eigen::RowVectorXf> results = tracker.update_public(dets, cates, scores);
    
    // Process results: [x1, y1, x2, y2, track_id, category, time_offset]
    for (const auto& res : results) {
        // Use tracking results...
    }
}
```

## Parameters

- **det_thresh**: Detection confidence threshold (default: 0.4)
- **max_age**: Maximum number of frames to keep a track alive without updates (default: 30)
- **min_hits**: Minimum number of detections before track is initialized (default: 3)
- **iou_threshold**: IoU threshold for association (default: 0.3)
- **delta_t**: Time steps for observation-centric reasoning (default: 3)
- **asso_func**: Association function - "iou", "giou", "diou", "ciou", or "ct_dist" (default: "iou")
- **inertia**: Weight for velocity direction consistency (default: 0.2)
- **use_byte**: Enable BYTE association for low-confidence detections (default: false)

## Association Functions

- **iou**: Intersection over Union
- **giou**: Generalized IoU
- **diou**: Distance IoU
- **ciou**: Complete IoU
- **ct_dist**: Center distance

## API Reference

### OCSort Class

#### Constructor
```cpp
OCSort(float det_thresh, int max_age = 30, int min_hits = 3,
       float iou_threshold = 0.3, int delta_t = 3,
       std::string asso_func = "iou", float inertia = 0.2,
       bool use_byte = false);
```

#### Methods
- `update(detections, img_info, img_size)`: Update tracker with detections
  - `detections`: Eigen::MatrixXf (N x 5) - [x1, y1, x2, y2, score]
  - `img_info`: Eigen::Vector2f - [height, width]
  - `img_size`: Eigen::Vector2f - [target_height, target_width]
  - Returns: `std::vector<Eigen::RowVectorXf>` - tracking results [x1, y1, x2, y2, track_id]

- `update_public(dets, cates, scores)`: Update tracker with category information
  - `dets`: Eigen::MatrixXf (N x 4) - [x1, y1, x2, y2]
  - `cates`: Eigen::VectorXi (N) - category IDs
  - `scores`: Eigen::VectorXf (N) - confidence scores
  - Returns: `std::vector<Eigen::RowVectorXf>` - tracking results [x1, y1, x2, y2, track_id, category, time_offset]

## Differences from Python Implementation

This C++ implementation provides equivalent functionality to the Python version with these considerations:

1. **Data Structures**: Uses Eigen matrices for efficient linear algebra operations
2. **Memory Management**: Manual memory management in C++ vs automatic in Python
3. **Performance**: C++ implementation offers better performance for real-time applications
4. **Type Safety**: Strong typing in C++ helps catch errors at compile time

## License

This implementation is based on the original OCSORT Python implementation. Please refer to the original project for licensing information.

## References

- Original OCSORT Paper: [Link to paper]
- SORT: Bewley et al., "Simple Online and Realtime Tracking"
- BYTE: Zhang et al., "Associating Objects with Transformers for Multi-Object Tracking"

## Contributing

Contributions are welcome! Please feel free to submit issues or pull requests.

## Acknowledgments

- Original Python OCSort implementation
- Eigen3 library for linear algebra operations
- LAPJV implementation for linear assignment
