#include "include/OCSort.hpp"
#include <Eigen/Dense>
#include <iostream>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <map>
#include <cmath>
#include <algorithm>
#include <filesystem>
#include <dirent.h>
#include <sys/stat.h>

/**
 * @brief Structure to hold detection data from CSV
 */
struct DetectionData {
    int frame;
    int class_id;
    std::string class_name;
    float x1, y1, x2, y2;
    float confidence;
};

/**
 * @brief Structure to hold tracking result
 */
struct TrackingResult {
    int frame;
    int track_id;
    int class_id;
    std::string class_name;
    float x1, y1, x2, y2;
    float confidence;
};

/**
 * @brief Read detections from CSV file
 * CSV format: frame, class_id, class_name, x1, y1, x2, y2, confidence
 * @param csv_path Path to the CSV file
 * @return Map of frame number to list of detections
 */
std::map<int, std::vector<DetectionData>> readDetectionsFromCSV(const std::string& csv_path) {
    std::map<int, std::vector<DetectionData>> frame_detections;
    std::ifstream csv_file(csv_path);
    
    if (!csv_file.is_open()) {
        std::cerr << "Error: Cannot open CSV file: " << csv_path << std::endl;
        return frame_detections;
    }
    
    std::string line;
    // Skip header line
    std::getline(csv_file, line);
    
    int line_count = 0;
    while (std::getline(csv_file, line)) {
        std::stringstream ss(line);
        std::string token;
        DetectionData detection;
        
            try {
            // Parse frame
            std::getline(ss, token, ',');
            detection.frame = std::stoi(token);  // Ensure frames start from 1 to match ground truth
            
            // Parse class_id
            std::getline(ss, token, ',');
            detection.class_id = std::stoi(token);
            
            // Parse class_name
            std::getline(ss, token, ',');
            detection.class_name = token;
            
            // Parse x1
            std::getline(ss, token, ',');
            detection.x1 = std::stof(token);
            
            // Parse y1
            std::getline(ss, token, ',');
            detection.y1 = std::stof(token);
            
            // Parse x2
            std::getline(ss, token, ',');
            detection.x2 = std::stof(token);
            
            // Parse y2
            std::getline(ss, token, ',');
            detection.y2 = std::stof(token);
            
            // Parse confidence
            std::getline(ss, token, ',');
            detection.confidence = std::stof(token);
            
            // Add to frame detections map
            frame_detections[detection.frame].push_back(detection);
            line_count++;
        } catch (const std::exception& e) {
            std::cerr << "Error parsing line " << line_count << ": " << e.what() << std::endl;
        }
    }
    
    csv_file.close();
    std::cout << "Read " << line_count << " detection lines from CSV" << std::endl;
    return frame_detections;
}

/**
 * @brief Convert detections to Eigen matrix format for tracker
 * Input format required by OCSort: x1, y1, x2, y2, confidence, class_id (6 columns)
 * @param detections Vector of detection data
 * @return Eigen matrix with columns: x1, y1, x2, y2, confidence, class_id
 */
Eigen::MatrixXf detectionsToMatrix(const std::vector<DetectionData>& detections) {
    Eigen::MatrixXf matrix(detections.size(), 6);
    
    for (size_t i = 0; i < detections.size(); ++i) {
        matrix(i, 0) = detections[i].x1;
        matrix(i, 1) = detections[i].y1;
        matrix(i, 2) = detections[i].x2;
        matrix(i, 3) = detections[i].y2;
        matrix(i, 4) = detections[i].confidence;
        matrix(i, 5) = detections[i].class_id;
    }
    
    return matrix;
}

/**
 * @brief Calculate IoU between two bounding boxes
 */
float calculateIoU(float x1_1, float y1_1, float x2_1, float y2_1,
                   float x1_2, float y1_2, float x2_2, float y2_2) {
    float x1 = std::max(x1_1, x1_2);
    float y1 = std::max(y1_1, y1_2);
    float x2 = std::min(x2_1, x2_2);
    float y2 = std::min(y2_1, y2_2);
    
    float inter_area = std::max(0.0f, x2 - x1) * std::max(0.0f, y2 - y1);
    float area1 = (x2_1 - x1_1) * (y2_1 - y1_1);
    float area2 = (x2_2 - x1_2) * (y2_2 - y1_2);
    float union_area = area1 + area2 - inter_area;
    
    return (union_area > 0) ? (inter_area / union_area) : 0.0f;
}

/**
 * @brief Match tracking results to original detections using IoU
 * @param tracks Tracker output (format: x1, y1, x2, y2, track_id)
 * @param detections Original detections
 * @return Vector of tracking results with class names
 */
std::vector<TrackingResult> matchTracksToDetections(
    const std::vector<Eigen::RowVectorXf>& tracks,
    const std::vector<DetectionData>& detections) {
    
    std::vector<TrackingResult> results;
    
    for (const auto& track : tracks) {
        float track_x1 = track[0];
        float track_y1 = track[1];
        float track_x2 = track[2];
        float track_y2 = track[3];
        int track_id = static_cast<int>(track[4]);
        
        // Find the best matching detection based on IoU
        float best_iou = 0.0f;
        int best_det_idx = -1;
        
        for (size_t i = 0; i < detections.size(); ++i) {
            const auto& det = detections[i];
            
            float iou = calculateIoU(track_x1, track_y1, track_x2, track_y2,
                                    det.x1, det.y1, det.x2, det.y2);
            
            if (iou > best_iou) {
                best_iou = iou;
                best_det_idx = i;
            }
        }
        
        TrackingResult result;
        result.frame = detections[0].frame;
        result.track_id = track_id;
        
        if (best_det_idx >= 0 && best_iou > 0.5f) {
            result.class_id = detections[best_det_idx].class_id;
            result.class_name = detections[best_det_idx].class_name;
            result.x1 = detections[best_det_idx].x1;
            result.y1 = detections[best_det_idx].y1;
            result.x2 = detections[best_det_idx].x2;
            result.y2 = detections[best_det_idx].y2;
            result.confidence = detections[best_det_idx].confidence;
        } else {
            result.class_id = 0;
            result.class_name = "unknown";
            result.x1 = track_x1;
            result.y1 = track_y1;
            result.x2 = track_x2;
            result.y2 = track_y2;
            result.confidence = 1.0f;
        }
        
        results.push_back(result);
    }
    
    return results;
}

/**
 * @brief Process a single CSV file and save tracking results
 * @param csv_path Path to input CSV file
 * @param output_path Path to output tracking results
 * @param det_thresh Detection threshold
 * @param max_age Maximum age for tracks
 * @param min_hits Minimum hits for track initialization
 * @param iou_threshold IoU threshold for matching
 * @param delta_t Delta T parameter
 * @param asso_func Association function
 * @param inertia Inertia parameter
 * @param use_byte Whether to use BYTE tracker
 */
void processSingleVideo(const std::string& csv_path, const std::string& output_path,
                       float det_thresh, int max_age, int min_hits, float iou_threshold,
                       int delta_t, const std::string& asso_func, float inertia, bool use_byte) {
    
    std::cout << "\n========================================" << std::endl;
    std::cout << "Processing: " << csv_path << std::endl;
    std::cout << "Output to: " << output_path << std::endl;
    std::cout << "========================================" << std::endl;
    
    // Read detections from CSV
    std::cout << "Reading detections from CSV..." << std::endl;
    std::map<int, std::vector<DetectionData>> frame_detections = readDetectionsFromCSV(csv_path);
    
    if (frame_detections.empty()) {
        std::cerr << "Error: No detections found in CSV file!" << std::endl;
        return;
    }
    
    std::cout << "Loaded detections for " << frame_detections.size() << " frames" << std::endl;
    
    // Initialize tracker
    std::cout << "Initializing OCSort tracker..." << std::endl;
    ocsort::OCSort tracker(det_thresh, max_age, min_hits, iou_threshold, 
                          delta_t, asso_func, inertia, use_byte);
    
    // Open output CSV file
    std::ofstream output_csv(output_path);
    if (!output_csv.is_open()) {
        std::cerr << "Error: Cannot create output CSV file: " << output_path << std::endl;
        return;
    }
    
    // Write header
    output_csv << "frame,track_id,class_id,class_name,x1,y1,x2,y2,confidence" << std::endl;
    
    // Process each frame
    std::cout << "Processing frames..." << std::endl;
    int total_tracks = 0;
    int total_detections_processed = 0;
    
    for (const auto& [frame_num, detections] : frame_detections) {
        // Convert detections to matrix format (x1, y1, x2, y2, confidence, class_id)
        Eigen::MatrixXf dets = detectionsToMatrix(detections);
        
        // Update tracker
        Eigen::Vector2f img_info(1080.0f, 1920.0f);
        Eigen::Vector2f img_size(1080.0f, 1920.0f);
        
        std::vector<Eigen::RowVectorXf> tracks = tracker.update(dets, img_info, img_size);
        
        // Match tracks to detections and get class names
        std::vector<TrackingResult> results = matchTracksToDetections(tracks, detections);
        
        // Write tracking results to CSV
        for (const auto& result : results) {
            output_csv << result.frame << ","
                      << result.track_id << ","
                      << result.class_id << ","
                      << result.class_name << ","
                      << result.x1 << ","
                      << result.y1 << ","
                      << result.x2 << ","
                      << result.y2 << ","
                      << result.confidence << std::endl;
            total_tracks++;
        }
        
        total_detections_processed += detections.size();
        
        // Print progress every 30 frames
        if (frame_num % 30 == 0) {
            std::cout << "Progress: Processed frame " << frame_num << " (" 
                      << detections.size() << " detections, " 
                      << tracks.size() << " active tracks)" << std::endl;
        }
    }
    
    output_csv.close();
    
    std::cout << "----------------------------------------" << std::endl;
    std::cout << "Processing complete for this video!" << std::endl;
    std::cout << "Total frames processed: " << frame_detections.size() << std::endl;
    std::cout << "Total detections processed: " << total_detections_processed << std::endl;
    std::cout << "Total tracking results: " << total_tracks << std::endl;
    std::cout << "========================================" << std::endl;
}

int main(int argc, char* argv[]) {
    // Hardcoded paths
    std::string csv_path = "/home/agnik/from_sourabh/detections/dog_boy_field/detection.csv";
    std::string output_path = "/home/agnik/trackeval/Trackers/OCSORT_C++_PD_DETECTOR/dog_boy_field/tracking_data.csv";
    
    // Tracker parameters - optimized to reduce ID switches
    float det_thresh = 0.6f;   // Keep original threshold to reduce false tracks
    int max_age = 60;           // Longer track lifetime to reduce ID switches  
    int min_hits = 1;           // Require more hits for track initialization to reduce fragmentation
    float iou_threshold = 0.6f;  // Standard IoU for good balance
    int delta_t = 5;            // Moderate temporal window
    std::string asso_func = "iou";  // Use standard IoU for better stability
    float inertia = 0.2f;       // Higher inertia to reduce track switching
    bool use_byte = true;
    
    std::cout << "========================================" << std::endl;
    std::cout << "OCSort C++ Tracker" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Input CSV: " << csv_path << std::endl;
    std::cout << "Output CSV: " << output_path << std::endl;
    std::cout << "Parameters:" << std::endl;
    std::cout << "  Detection threshold: " << det_thresh << std::endl;
    std::cout << "  Max age: " << max_age << std::endl;
    std::cout << "  Min hits: " << min_hits << std::endl;
    std::cout << "  IoU threshold: " << iou_threshold << std::endl;
    std::cout << "  Delta T: " << delta_t << std::endl;
    std::cout << "  Association function: " << asso_func << std::endl;
    std::cout << "  Inertia: " << inertia << std::endl;
    std::cout << "  Use BYTE: " << (use_byte ? "true" : "false") << std::endl;
    std::cout << "========================================" << std::endl;
    
    // Process the single video
    try {
        processSingleVideo(csv_path, output_path, det_thresh, max_age, min_hits, 
                         iou_threshold, delta_t, asso_func, inertia, use_byte);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
    
    std::cout << "\nProcessing complete!" << std::endl;
    
    return 0;
}
