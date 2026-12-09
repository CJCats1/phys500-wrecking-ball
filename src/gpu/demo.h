#pragma once
// Control schedule is based on physics ticks, independent of rendering.
struct GuidedDemo {
 static constexpr int duration=2880;
 static const char* stage(int tick){
  if(tick<720)return "1 / 5 - Natural swing and wall impact";
  if(tick<1200)return "2 / 5 - Drive both tracks forward";
  if(tick<1680)return "3 / 5 - Counter-drive to turn";
  if(tick<2160)return "4 / 5 - Raise, slew and winch";
  return "5 / 5 - Release controls and observe";
 }
 static void controls(int tick,float& left,float& right,Vector3& input){
  left=tick>=720&&tick<1680?-1:0;
  right=tick>=720&&tick<1200?-1:(tick>=1200&&tick<1680?1:0);
  input=tick>=1680&&tick<2160?Vector3{1,1,-1}:Vector3{};
 }
};
struct DemoRecorder {
 FILE* pipe=nullptr;
 explicit DemoRecorder(bool enabled,const char* output="gpu_classroom_demo.mp4"){if(enabled){std::string command="ffmpeg -loglevel error -y -f rawvideo -pixel_format rgba -video_size 1280x800 -framerate 60 -i - -an -c:v libx264 -preset veryfast -crf 22 -pix_fmt yuv420p ";command+=output;pipe=popen(command.c_str(),"w");if(!pipe)throw std::runtime_error("Cannot start ffmpeg for demo export");}}
 void frame(){if(!pipe)return;Image image=LoadImageFromScreen();ImageFormat(&image,PIXELFORMAT_UNCOMPRESSED_R8G8B8A8);size_t bytes=size_t(image.width)*image.height*4;size_t written=fwrite(image.data,1,bytes,pipe);UnloadImage(image);if(written!=bytes)throw std::runtime_error("Demo video export failed");}
 bool finish(){if(!pipe)return true;auto* p=pipe;pipe=nullptr;return pclose(p)==0;}
 ~DemoRecorder(){if(pipe)pclose(pipe);}
};
