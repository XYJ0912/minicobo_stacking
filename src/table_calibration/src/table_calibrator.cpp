#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <table_calibration/opencv_helpers.hpp>
#include <table_calibration/srv/calibrate_board.hpp>
#include <filesystem>
#include <chrono>
#include <algorithm>
#include <sstream>
using namespace table_calibration;
using namespace std::chrono_literals;
class Calibrator : public rclcpp::Node {
  using Image=sensor_msgs::msg::Image;
  using Info=sensor_msgs::msg::CameraInfo;
  using Trigger=std_srvs::srv::Trigger;
  using Cal=table_calibration::srv::CalibrateBoard;
  int cols_,rows_; double square_,rms_limit_,max_limit_;
  bool use_k_,overwrite_;
  std::string board_frame_,output_;
  Image::ConstSharedPtr image_; Info::ConstSharedPtr info_;
  std::chrono::steady_clock::time_point received_;
  cv::Mat frozen_,k_,d_;
  std_msgs::msg::Header header_;
  std::vector<cv::Point2f> corners_;
  rclcpp::Subscription<Image>::SharedPtr img_sub_;
  rclcpp::Subscription<Info>::SharedPtr info_sub_;
  rclcpp::Publisher<Image>::SharedPtr debug_;
  rclcpp::Service<Trigger>::SharedPtr inspect_;
  rclcpp::Service<Cal>::SharedPtr calibrate_;
  int index(int id) const {return ((id&2)?(rows_-1)*cols_:0)+((id&1)?cols_-1:0);}
  void publish(const cv::Mat &view,const std::string &filename) {
    std::filesystem::create_directories(output_);
    if(!cv::imwrite((std::filesystem::path(output_)/filename).string(),view))
      throw std::runtime_error("Could not write inspection image");
    debug_->publish(*cv_bridge::CvImage(header_,"bgr8",view).toImageMsg());
  }
  void inspect(const std::shared_ptr<Trigger::Response>& res) {
    corners_.clear(); frozen_.release(); k_.release(); d_.release();
    try {
      if(!image_||std::chrono::steady_clock::now()-received_>15s)
        throw std::runtime_error("No recent image (3 s); check image topic");
      if(image_->header.frame_id.empty()) throw std::runtime_error("Empty image frame_id");
      if(use_k_) {
        if(!info_||info_->header.frame_id!=image_->header.frame_id||
            info_->width!=image_->width||info_->height!=image_->height)
          throw std::runtime_error("CameraInfo missing or frame/dimensions mismatch");
        if(info_->binning_x>1||info_->binning_y>1||info_->roi.x_offset||info_->roi.y_offset||
            (info_->roi.width&&info_->roi.width!=image_->width)||
            (info_->roi.height&&info_->roi.height!=image_->height))
          throw std::runtime_error("Use full-resolution raw image without ROI/binning");
        if(info_->distortion_model!="plumb_bob"&&info_->distortion_model!="rational_polynomial")
          throw std::runtime_error("Unsupported distortion model");
        k_=cv::Mat(3,3,CV_64F,const_cast<double*>(info_->k.data())).clone();
        d_=cv::Mat(info_->d,true).reshape(1,1);
        validate_intrinsics(k_,d_);
      }
      header_=image_->header;
      frozen_=cv_bridge::toCvCopy(image_,"bgr8")->image.clone();
      cv::Mat gray; cv::cvtColor(frozen_,gray,cv::COLOR_BGR2GRAY);
      cv::Size size(cols_,rows_);
      bool found=cv::findChessboardCornersSB(gray,size,corners_,cv::CALIB_CB_NORMALIZE_IMAGE);
      if(!found) {
        found=cv::findChessboardCorners(gray,size,corners_,cv::CALIB_CB_ADAPTIVE_THRESH|cv::CALIB_CB_NORMALIZE_IMAGE);
        if(found) cv::cornerSubPix(gray,corners_,{5,5},{-1,-1},
          {cv::TermCriteria::EPS|cv::TermCriteria::MAX_ITER,30,0.01});
      }
      if(!found||corners_.size()!=static_cast<size_t>(cols_*rows_))
        throw std::runtime_error("Checkerboard not detected; check 9x6 INNER corners, lighting and visibility");
      cv::Mat view=frozen_.clone();
      cv::drawChessboardCorners(view,size,corners_,true);
      for(int i=0;i<4;++i) {
        auto p=corners_[index(i)]; cv::circle(view,p,12,{0,255,255},3);
        cv::putText(view,std::to_string(i),p+cv::Point2f(10,-10),cv::FONT_HERSHEY_SIMPLEX,1.0,{0,0,255},3);
      }
      publish(view,"board_inspection.png");
      res->success=true; res->message="Inspect labelled corners 0..3; choose physical origin then call calibrate";
    }catch(const std::exception&e){corners_.clear();res->success=false;res->message=e.what();}
  }
  void calibrate(const std::shared_ptr<Cal::Request>& req,const std::shared_ptr<Cal::Response>& res) {
    try {
      int origin=req->origin_corner;
      if(origin>3||corners_.size()!=static_cast<size_t>(cols_*rows_))
        throw std::runtime_error("Call inspect successfully first; origin must be 0..3");
      std::vector<cv::Point2f> board;
      std::vector<cv::Point3f> object;
      for(int r=0;r<rows_;++r) for(int c=0;c<cols_;++c) {
        auto p=board_coordinate(c,r,cols_,rows_,origin,square_);
        board.emplace_back(p.x,p.y); object.emplace_back(p.x,p.y,0);
      }
      auto und=corrected(corners_,use_k_,k_,d_);
      cv::Mat h=cv::findHomography(und,board,0);
      auto a=to_array(h); double sum=0,maxe=0;
      for(size_t i=0;i<und.size();++i) {
        auto p=project(a,und[i].x,und[i].y);
        if(!p) throw std::runtime_error("Invalid projected corner");
        double e=1000*std::hypot(p->x-board[i].x,p->y-board[i].y);
        sum+=e*e; maxe=std::max(maxe,e);
      }
      res->rms_error_mm=std::sqrt(sum/und.size()); res->max_error_mm=maxe;
      if(res->rms_error_mm>rms_limit_||maxe>max_limit_) throw std::runtime_error("Residual exceeds limit; recheck board and camera");
      cv::Mat rvec,tvec,rot;
      if(use_k_) {
        if(!cv::solvePnP(object,corners_,k_,d_,rvec,tvec,false,cv::SOLVEPNP_ITERATIVE))
          throw std::runtime_error("solvePnP failed");
        cv::Rodrigues(rvec,rot);
        if(!cv::checkRange(rot)||!cv::checkRange(tvec)||tvec.at<double>(2)<=0)
          throw std::runtime_error("Invalid pose");
      }
      std::filesystem::create_directories(output_);
      auto path=std::filesystem::path(output_)/"calibration.yaml";
      if(std::filesystem::exists(path)&&!overwrite_) throw std::runtime_error("calibration.yaml exists; choose new output_dir or overwrite:=true");
      auto temp=std::filesystem::path(output_)/"calibration.tmp.yaml";
      cv::FileStorage fs(temp.string(),cv::FileStorage::WRITE);
      if(!fs.isOpened()) throw std::runtime_error("Cannot open output YAML");
      fs<<"schema_version"<<1<<"image_width"<<frozen_.cols<<"image_height"<<frozen_.rows
        <<"camera_frame"<<header_.frame_id<<"board_frame"<<board_frame_
        <<"cols"<<cols_<<"rows"<<rows_<<"square_size_m"<<square_
        <<"origin_corner"<<origin<<"use_camera_info"<<int(use_k_)<<"H_pixel_to_board"<<h
        <<"rms_error_mm"<<res->rms_error_mm<<"max_error_mm"<<maxe;
      if(use_k_) fs<<"K"<<k_<<"D"<<d_<<"R_camera_from_board"<<rot<<"t_camera_from_board"<<tvec;
      fs.release();
      cv::Mat view=frozen_.clone();
      auto o=corners_[index(origin)],x=corners_[index(origin^1)],y=corners_[index(origin^2)];
      cv::arrowedLine(view,o,x,{0,0,255},3); cv::arrowedLine(view,o,y,{0,255,0},3);
      cv::putText(view,"O",o,cv::FONT_HERSHEY_SIMPLEX,0.8,{255,0,0},2);
      cv::putText(view,"+X",x,cv::FONT_HERSHEY_SIMPLEX,0.8,{0,0,255},2);
      cv::putText(view,"+Y",y,cv::FONT_HERSHEY_SIMPLEX,0.8,{0,255,0},2);
      publish(view,"board_calibrated.png");
      std::filesystem::rename(temp,path);
      res->success=true; res->message="Saved "+path.string()+"; XY in metres on the board plane; confirm axes";
      if(!use_k_) res->message+="; APPROXIMATE: distortion not corrected";
    }catch(const std::exception&e){res->success=false;res->message=e.what();}
  }
 public:
  Calibrator():Node("table_calibrator") {
    cols_=declare_parameter<int>("cols",9); rows_=declare_parameter<int>("rows",6);
    square_=declare_parameter<double>("square_size_m",0.025);
    board_frame_=declare_parameter<std::string>("board_frame","table_frame");
    output_=declare_parameter<std::string>("output_dir","/tmp/table_calibration");
    use_k_=declare_parameter<bool>("use_camera_info",true);
    overwrite_=declare_parameter<bool>("overwrite",false);
    rms_limit_=declare_parameter<double>("max_rms_mm",2.0);
    max_limit_=declare_parameter<double>("max_corner_error_mm",4.0);
    if(cols_<3||rows_<3||cols_>100||rows_>100||!std::isfinite(square_)||square_<=0||
        board_frame_.empty()||!std::isfinite(rms_limit_)||!std::isfinite(max_limit_)||rms_limit_<=0||max_limit_<=0)
      throw std::runtime_error("Invalid calibration parameters");
    auto it=declare_parameter<std::string>("image_topic","/camera/image_raw");
    auto ct=declare_parameter<std::string>("camera_info_topic","/camera/camera_info");
    img_sub_=create_subscription<Image>(it,rclcpp::SensorDataQoS(),[this](Image::ConstSharedPtr msg){image_=msg;received_=std::chrono::steady_clock::now();});
    info_sub_=create_subscription<Info>(ct,rclcpp::SensorDataQoS(),[this](Info::ConstSharedPtr msg){info_=msg;});
    debug_=create_publisher<Image>("/table_calibration/debug_image",rclcpp::QoS(1).transient_local());
    inspect_=create_service<Trigger>("/table_calibration/inspect",[this](const std::shared_ptr<Trigger::Request>,std::shared_ptr<Trigger::Response> s){inspect(s);});
    calibrate_=create_service<Cal>("/table_calibration/calibrate",[this](const std::shared_ptr<Cal::Request> q,std::shared_ptr<Cal::Response> s){calibrate(q,s);});
    RCLCPP_INFO(get_logger(),"Ready: call /table_calibration/inspect");
  }
};
int main(int argc,char**argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<Calibrator>());}catch(const std::exception&e){RCLCPP_ERROR(rclcpp::get_logger("table_calibrator"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();}
