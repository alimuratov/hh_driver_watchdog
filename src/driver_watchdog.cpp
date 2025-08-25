#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <ros/master.h>
#include <sensor_msgs/PointCloud2.h>
#include <diagnostic_updater/diagnostic_updater.h>
#include <diagnostic_updater/publisher.h>
#include <std_msgs/Float64.h>
#include <sensor_msgs/NavSatFix.h>

class DriverWatchdog {
public:
    // C++  constructs data members before it executes the body of the constructor, so you must supply their initial valuies in the initializer list
    DriverWatchdog(ros::NodeHandle& nh, ros::NodeHandle& pnh) : updater_(nh, pnh, "driver_watchdog")
    {
        
        std::string cam_topic, lidar_topic, imu_topic, gps_topic;

        pnh.param<std::string>("camera_topic", cam_topic, std::string("/left_camera/image"));
        pnh.param<std::string>("lidar_topic", lidar_topic, std::string("/livox/lidar"));
        pnh.param<std::string>("imu_topic", imu_topic, std::string("/livox/imu"));
        pnh.param<std::string>("gps_topic", gps_topic, std::string("/gps/fix"));
        pnh.param<double>("camera_min_freq", cam_min_, 8.0);
        pnh.param<double>("camera_max_freq", cam_max_, 11.0);
        pnh.param<double>("lidar_min_freq", lidar_min_, 8.0);
        pnh.param<double>("lidar_max_freq", lidar_max_, 11.0);
        pnh.param<double>("imu_min_freq", imu_min_, 100.0);
        pnh.param<double>("imu_max_freq", imu_max_, 300.0);
        pnh.param<double>("gps_max_freq", gps_max_, 1000.0);
        pnh.param<double>("gps_min_freq", gps_min_, 0.1);

        // the third parameter is Tolerance with which bounds must be satisfied.
        // Acceptable values are from *min_freq_ * (1 - torelance_) to *max_freq_ * (1 + tolerance_).
        // the fourth parameter is window: Number of events to consider in the statistics.
        diagnostic_updater::FrequencyStatusParam cam_param(&cam_min_, &cam_max_, 0.0, 10);
        diagnostic_updater::FrequencyStatusParam lidar_param(&lidar_min_, &lidar_max_, 0.1, 10);
        diagnostic_updater::FrequencyStatusParam imu_param(&imu_min_, &imu_max_, 0.1, 10);
        diagnostic_updater::FrequencyStatusParam gps_param(&gps_min_, &gps_max_, 0.1, 10);
        //diagnostic_updater:;FrequencyStatusParam gps_param(&gps_min_, )
        pnh.param<std::string>("camera_topic", cam_topic, std::string("/left_camera/image"));
        pnh.param<std::string>("lidar_topic", lidar_topic, std::string("/livox/lidar"));
        pnh.param<std::string>("imu_topic", imu_topic, std::string("/livox/imu"));
        pnh.param<std::string>("gps_topic", gps_topic, std::string("/gps/fix"));
        pnh.param<double>("camera_min_freq", cam_min_, 8.0);
        pnh.param<double>("camera_max_freq", cam_max_, 11.0);
        pnh.param<double>("lidar_min_freq", lidar_min_, 8.0);
        pnh.param<double>("lidar_max_freq", lidar_max_, 11.0);
        pnh.param<double>("imu_min_freq", imu_min_, 100.0);
        pnh.param<double>("imu_max_freq", imu_max_, 300.0);
        pnh.param<double>("gps_max_freq", gps_max_, 1000.0);
        pnh.param<double>("gps_min_freq", gps_min_, 0.1);


        // diagnostic_updater::FrequencyStatusParam cam_param(&cam_min_, &cam_max_, 0.0, 10);
        // diagnostic_updater::FrequencyStatusParam lidar_param(&lidar_min_, &lidar_max_, 0.1, 10);
        // diagnostic_updater::FrequencyStatusParam imu_param(&imu_min_, &imu_max_, 0.1, 10);
        // diagnostic_updater::FrequencyStatusParam gps_param(&gps_min_, &gps_max_, 0.1, ,10);

        // std::make_shared<> is a better choice here because it constructs the object and creates a shared_ptr in a single step
        // using .reset() accomplishes the same in two steps: "new" builds the raw object, then "reset" replaces whatever the smart pointer previously held with that raw pointer: so 2 steps in total
        // camera_freq_task_.reset(new diagnostic_updater::FrequencyStatus(cam_param));
        camera_freq_task_ = std::make_shared<diagnostic_updater::FrequencyStatus>(cam_param, "camera_rate"); 
        gps_freq_task_ = std::make_shared<diagnostic_updater::FrequencyStatus>(gps_param, "gps_rate");
        bool lidarAvailable = isPointCloud2Topic(lidar_topic); // check if the topic is advertised
        if (lidarAvailable) { 
            lidar_freq_task_ = std::make_shared<diagnostic_updater::FrequencyStatus>(lidar_param, "lidar_rate");
        } else {
            lidar_freq_task_ = std::make_shared<diagnostic_updater::FrequencyStatus>(imu_param, "lidar_rate");
        }            
        // gives the diagnostic message a human-readable hardware identifier
        updater_.setHardwareID("Camera+Lidar+GPS");

        // Register FrequencyStatus objects with the diagnostic_updater::Updater
        // So that every time updater_.update() runs, the updater invokes each task corresponding to FrequnecyStatus objects asking to fill a 
        // diagnostic_msgs/DiagnosticStatus message that reports whether the observed message frequency is within the expected range. 
        // the name you pass ("camera_rate") becomes the name field of the status record
        updater_.add(*camera_freq_task_);
        updater_.add(*lidar_freq_task_);
        updater_.add(*gps_freq_task_);
        
        // tick() records the arrival time
        // when updater_.update() runs, FrequencyStatus object computes the observed publish rate from those ticks and reports OK / STALE accordingly
        cam_sub_ = nh.subscribe<sensor_msgs::Image>(cam_topic, 10, [this](const sensor_msgs::ImageConstPtr&) { 
            camera_freq_task_->tick(); 
        }); 

        gps_sub_ = nh.subscribe<sensor_msgs::NavSatFix>(gps_topic, 10, [this](const sensor_msgs::NavSatFixConstPtr&) { 
            gps_freq_task_->tick(); 
        }); 

        if (lidarAvailable)
            lidar_sub_ = nh.subscribe<sensor_msgs::PointCloud2>(lidar_topic, 10, [this](const sensor_msgs::PointCloud2ConstPtr&) { 
                lidar_freq_task_->tick(); 
            });
        else {
            lidar_sub_ = nh.subscribe<sensor_msgs::Imu>(imu_topic, 10, [this](const sensor_msgs::ImuConstPtr&) { 
                lidar_freq_task_->tick(); 
            });
        }


        // --- NEW: Add offset monitoring ---
        std::string offset_topic;
        pnh.param<std::string>("offset_topic", offset_topic, "/average_offset");
        pnh.param<double>("offset_threshold", offset_threshold, 10000000.0); // Reads from param file, defaults to 20.0

        // Add a new diagnostic task that calls our custom check function
        updater_.add("Offset Accuracy", this, &DriverWatchdog::checkOffset);

        // Subscribe to the offset topic
        offset_sub_ = nh.subscribe<std_msgs::Float64>(offset_topic, 1, &DriverWatchdog::offsetCallback, this);
        // --- END NEW ---


        diag_timer_ = nh.createTimer(ros::Duration(1.0), [this](const ros::TimerEvent&) { updater_.update(); });
    }
private:
    diagnostic_updater::Updater updater_;

    // FrequencyStatus objects must not be declared as plain members to avoid forcing compiler to default-construct them
    std::shared_ptr<diagnostic_updater::FrequencyStatus> camera_freq_task_;
    std::shared_ptr<diagnostic_updater::FrequencyStatus> lidar_freq_task_;
    std::shared_ptr<diagnostic_updater::FrequencyStatus> gps_freq_task_;

    double cam_min_, cam_max_;
    double lidar_min_, lidar_max_;
    double imu_min_, imu_max_;
    double gps_min_, gps_max_;

    ros::Subscriber cam_sub_;
    ros::Subscriber lidar_sub_; 
    ros::Subscriber gps_sub_;

    ros::Timer diag_timer_; 

     // Member variables for offset monitoring 
    ros::Subscriber offset_sub_;
    double latest_offset_ms_ = 10000000000000000000.0; // in milliseconds
    double offset_threshold;

    // Callback functions for offset monitoring
    // This callback runs every time a message is received on the offset topic
    void offsetCallback(const std_msgs::Float64::ConstPtr& msg)
    {
        latest_offset_ms_ = msg->data;
    }

    // This diagnostic function is called by updater_.update()
    void checkOffset(diagnostic_updater::DiagnosticStatusWrapper &stat)
    {
        if (latest_offset_ms_ > offset_threshold) {
            // Report a warning if the offset is above the threshold
            stat.summary(diagnostic_msgs::DiagnosticStatus::WARN, "Offset is inaccurate.");
        } else {
            // Report OK if the value is within the acceptable range
            stat.summary(diagnostic_msgs::DiagnosticStatus::OK, "Offset is accurate.");
        }
        // Add details to the diagnostic message for easier debugging
        stat.add("Current Offset (ms)", latest_offset_ms_);
        stat.add("Accuracy Threshold (ms)", offset_threshold);
    }

    bool isPointCloud2Topic(const std::string& topic_name) {
        std::vector<ros::master::TopicInfo> topics;
        if (!ros::master::getTopics(topics))                       // query the master
            return false;                                          // roscore not reachable

        const std::string desired = "sensor_msgs/PointCloud2";     // fully-qualified type
        for (const auto& t : topics)
            if (t.name == topic_name)
                return t.datatype == desired;                      // true if match

        return false;                                              // topic not advertised
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "driver_watchdog");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    DriverWatchdog watchdog(nh, pnh); 

    ros::spin();
    return 0; 
}