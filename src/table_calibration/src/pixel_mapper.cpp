#include <rclcpp/rclcpp.hpp>
#include <table_calibration/srv/pixel_to_board.hpp>
#include <table_calibration/opencv_helpers.hpp>
#include <cmath>
using namespace table_calibration;
class Mapper : public rclcpp::Node {
  using S=table_calibration::srv::PixelToBoard;
  rclcpp::Service<S>::SharedPtr service_;
  Homography h_; cv::Mat k_,d_; bool use_k_;
  int width_,height_,cols_,rows_; double square_,extra_;
  std::string camera_,board_;
  void call(const std::shared_ptr<S::Request>& q,const std::shared_ptr<S::Response>& s) {
    try {
      if(q->image_header.frame_id!=camera_||q->image_width!=static_cast<unsigned>(width_)||
         q->image_height!=static_cast<unsigned>(height_))
        throw std::runtime_error("Image frame or resolution differs from calibration");
      if(!std::isfinite(q->u)||!std::isfinite(q->v)||q->u<0||q->v<0||q->u>=width_||q->v>=height_)
        throw std::runtime_error("Pixel must lie inside original raw image");
      auto und=corrected({cv::Point2f(q->u,q->v)},use_k_,k_,d_);
      auto p=project(h_,und[0].x,und[0].y);
      if(!p||!within(*p,(cols_-1)*square_,(rows_-1)*square_,extra_+0.001))
        throw std::runtime_error("Outside calibrated checkerboard area");
      s->board_point.header=q->image_header;
      s->board_point.header.frame_id=board_;
      s->board_point.point.x=p->x;s->board_point.point.y=p->y;s->board_point.point.z=0.0;
      s->success=true;s->message="OK: metres, board plane only";
      if(!use_k_) s->message+="; APPROXIMATE: distortion uncorrected";
      if(!within(*p,(cols_-1)*square_,(rows_-1)*square_))
        s->message+="; EXTRAPOLATION: verify accuracy";
    }catch(const std::exception&e){s->success=false;s->message=e.what();}
  }
 public:
  Mapper():Node("pixel_mapper"){
    std::string path=declare_parameter<std::string>("calibration_file","/tmp/table_calibration/calibration.yaml");
    extra_=declare_parameter<double>("max_extrapolation_m",0.0);
    if(!std::isfinite(extra_)||extra_<0) throw std::runtime_error("Invalid extrapolation margin");
    cv::FileStorage fs(path,cv::FileStorage::READ);
    if(!fs.isOpened()) throw std::runtime_error("Cannot open "+path);
    int version=0,flag=-1; cv::Mat h;
    for(const auto* key:{"schema_version","image_width","image_height","camera_frame","board_frame",
         "cols","rows","square_size_m","use_camera_info","H_pixel_to_board"})
      if(fs[key].empty()) throw std::runtime_error(std::string("Missing YAML key: ")+key);
    fs["schema_version"]>>version;fs["image_width"]>>width_;fs["image_height"]>>height_;
    fs["camera_frame"]>>camera_;fs["board_frame"]>>board_;fs["cols"]>>cols_;fs["rows"]>>rows_;
    fs["square_size_m"]>>square_;fs["use_camera_info"]>>flag;fs["H_pixel_to_board"]>>h;
    if(version!=1||width_<=0||height_<=0||camera_.empty()||board_.empty()||cols_<3||rows_<3||
        !std::isfinite(square_)||square_<=0||(flag!=0&&flag!=1))
      throw std::runtime_error("Invalid calibration metadata");
    h_=to_array(h);use_k_=flag==1;
    if(use_k_){fs["K"]>>k_;fs["D"]>>d_;validate_intrinsics(k_,d_);}
    if(!use_k_) RCLCPP_WARN(get_logger(),"Approximate mapping: distortion uncorrected");
    service_=create_service<S>("/table_calibration/pixel_to_board",
        [this](const std::shared_ptr<S::Request> q,std::shared_ptr<S::Response> s){call(q,s);});
    RCLCPP_INFO(get_logger(),"Loaded %s; ready",path.c_str());
  }
};
int main(int argc,char**argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<Mapper>());}catch(const std::exception&e){RCLCPP_ERROR(rclcpp::get_logger("pixel_mapper"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();}
