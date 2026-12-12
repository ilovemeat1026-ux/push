// Framed RGB-D stream to a local pipe; no robot control.
#include <librealsense2/rs.hpp>
#include <iostream>
#include <sstream>
#include <cstdint>

int main() {
  try {
    rs2::context context;
    if (context.query_devices().size()!=1) throw std::runtime_error("expected one RealSense camera");
    rs2::pipeline pipeline(context); rs2::config config;
    config.enable_stream(RS2_STREAM_COLOR,640,480,RS2_FORMAT_BGR8,15);
    config.enable_stream(RS2_STREAM_DEPTH,640,480,RS2_FORMAT_Z16,15);
    pipeline.start(config);
    rs2::align align(RS2_STREAM_COLOR);
    for(int i=0;i<15;++i) pipeline.wait_for_frames(5000);
    while(std::cout.good()) {
      auto frames=align.process(pipeline.wait_for_frames(5000)).as<rs2::frameset>();
      auto color=frames.get_color_frame(); auto depth=frames.get_depth_frame();
      if(!color || !depth) continue;
      auto intr=color.get_profile().as<rs2::video_stream_profile>().get_intrinsics();
      std::ostringstream meta;
      meta<<"{\"width\":"<<intr.width<<",\"height\":"<<intr.height
          <<",\"fx\":"<<intr.fx<<",\"fy\":"<<intr.fy<<",\"cx\":"<<intr.ppx<<",\"cy\":"<<intr.ppy
          <<",\"distortion_model\":"<<int(intr.model)<<",\"distortion_coeffs\":[";
      for(int i=0;i<5;++i){if(i)meta<<",";meta<<intr.coeffs[i];}
      meta<<"],\"depth_units_m\":"<<depth.get_units()<<",\"depth_aligned_to\":\"color\""
          <<",\"color_timestamp_ms\":"<<color.get_timestamp()<<",\"depth_timestamp_ms\":"<<depth.get_timestamp()
          <<",\"frame_number\":"<<color.get_frame_number()<<"}";
      const auto header=meta.str(); uint32_t size=header.size();
      char prefix[4]={char(size&255),char((size>>8)&255),char((size>>16)&255),char((size>>24)&255)};
      std::cout.write(prefix,4); std::cout.write(header.data(),header.size());
      for(int y=0;y<intr.height;++y)
        std::cout.write(static_cast<const char*>(color.get_data())+y*color.get_stride_in_bytes(),intr.width*3);
      // Target Orin and desktop test hosts use little-endian Z16.
      for(int y=0;y<intr.height;++y)
        std::cout.write(static_cast<const char*>(depth.get_data())+y*depth.get_stride_in_bytes(),intr.width*2);
      std::cout.flush();
    }
    pipeline.stop(); return 0;
  } catch(const std::exception& e) { std::cerr<<e.what()<<std::endl; return 1; }
}
