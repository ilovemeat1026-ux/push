// Capture one calibrated RGB-D observation. No robot control or persistent camera settings.
#include <librealsense2/rs.hpp>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <cstdint>

int main(int argc,char** argv) {
  if(argc!=2){std::cerr<<"usage: capture_rgbd OUTPUT_DIRECTORY\n";return 2;}
  std::string dir=argv[1];
  for(const auto* name:{"color.ppm","depth_aligned.pgm","camera.json"})
    if(std::ifstream(dir+"/"+name).good()){std::cerr<<"refusing to overwrite observation\n";return 2;}
  try {
    rs2::context context;auto devices=context.query_devices();
    if(devices.size()!=1)throw std::runtime_error("expected exactly one RealSense camera");
    rs2::pipeline pipeline(context);rs2::config config;
    config.enable_device(devices[0].get_info(RS2_CAMERA_INFO_SERIAL_NUMBER));
    config.disable_all_streams();
    config.enable_stream(RS2_STREAM_COLOR,640,480,RS2_FORMAT_RGB8,15);
    config.enable_stream(RS2_STREAM_DEPTH,640,480,RS2_FORMAT_Z16,15);
    pipeline.start(config);
    rs2::align align(RS2_STREAM_COLOR);rs2::frameset frames;
    for(int i=0;i<20;++i)frames=pipeline.wait_for_frames(5000);
    auto aligned=align.process(frames).as<rs2::frameset>();
    auto color=aligned.get_color_frame();auto depth=aligned.get_depth_frame();
    if(!color || !depth)throw std::runtime_error("RGB or aligned depth missing");
    if(color.get_width()!=depth.get_width() || color.get_height()!=depth.get_height())
      throw std::runtime_error("unaligned RGB-D dimensions");
    auto intr=color.get_profile().as<rs2::video_stream_profile>().get_intrinsics();
    std::ofstream rgb(dir+"/color.ppm",std::ios::binary);
    rgb<<"P6\n"<<color.get_width()<<" "<<color.get_height()<<"\n255\n";
    for(int y=0;y<color.get_height();++y)
      rgb.write(static_cast<const char*>(color.get_data())+y*color.get_stride_in_bytes(),color.get_width()*3);
    std::ofstream z(dir+"/depth_aligned.pgm",std::ios::binary);
    z<<"P5\n"<<depth.get_width()<<" "<<depth.get_height()<<"\n65535\n";
    size_t valid=0;
    for(int y=0;y<depth.get_height();++y){
      auto row=reinterpret_cast<const uint16_t*>(static_cast<const char*>(depth.get_data())+y*depth.get_stride_in_bytes());
      for(int x=0;x<depth.get_width();++x){uint16_t value=row[x];if(value)++valid;
        char bytes[2]={static_cast<char>(value>>8),static_cast<char>(value&255)};z.write(bytes,2);}
    }
    std::ofstream meta(dir+"/camera.json");
    meta<<"{\"width\":"<<intr.width<<",\"height\":"<<intr.height
        <<",\"fx\":"<<intr.fx<<",\"fy\":"<<intr.fy<<",\"cx\":"<<intr.ppx<<",\"cy\":"<<intr.ppy
        <<",\"distortion_model\":"<<int(intr.model)<<",\"distortion_coeffs\":[";
    for(int i=0;i<5;++i){if(i)meta<<",";meta<<intr.coeffs[i];}
    meta<<"],\"depth_units_m\":"<<depth.get_units()<<",\"depth_aligned_to\":\"color\""
        <<",\"color_timestamp_ms\":"<<color.get_timestamp()<<",\"depth_timestamp_ms\":"<<depth.get_timestamp()
        <<",\"valid_depth_fraction\":"<<double(valid)/(intr.width*intr.height)<<"}\n";
    if(!rgb || !z || !meta)throw std::runtime_error("failed to save RGB-D observation");
    pipeline.stop();
    std::cout<<"RGB-D observation saved; camera streams stopped\n";return 0;
  }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
