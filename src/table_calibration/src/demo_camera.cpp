#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <chrono>
class Demo : public rclcpp::Node {
  cv::Mat img_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::TimerBase::SharedPtr timer_;
public:
  Demo():Node("demo_camera"),img_(600,800,CV_8UC3,cv::Scalar(230,230,230)) {
    for(int r=0;r<7;++r) for(int c=0;c<10;++c) {
      int color=(r+c)%2?255:0;
      cv::rectangle(img_,cv::Rect(100+c*60,90+r*60,60,60),cv::Scalar(color,color,color),cv::FILLED);
    }
    pub_=create_publisher<sensor_msgs::msg::Image>("/camera/image_raw",rclcpp::SensorDataQoS());
    info_=create_publisher<sensor_msgs::msg::CameraInfo>("/camera/camera_info",rclcpp::SensorDataQoS());
    timer_=create_wall_timer(std::chrono::milliseconds(500),[this](){
      sensor_msgs::msg::CameraInfo m;
      m.header.stamp=now(); m.header.frame_id="demo_camera_optical_frame";
      m.width=800;m.height=600;m.distortion_model="plumb_bob";m.d={0,0,0,0,0};
      m.k={800,0,400,0,800,300,0,0,1};m.r={1,0,0,0,1,0,0,0,1};
      m.p={800,0,400,0,0,800,300,0,0,0,1,0};
      info_->publish(m);pub_->publish(*cv_bridge::CvImage(m.header,"bgr8",img_).toImageMsg());
    });
  }
};
int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Demo>());rclcpp::shutdown();}
