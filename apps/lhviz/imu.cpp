#include "imu.hpp"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace imu {
namespace {
using V = Eigen::Vector3d;
constexpr ImU32 cyan = IM_COL32(69,221,217,255), gold = IM_COL32(255,185,91,255);
constexpr ImU32 white = IM_COL32(231,239,250,255), gray = IM_COL32(154,174,202,255);
constexpr ImU32 rule = IM_COL32(44,61,82,255);

void Label(float x, float y, float size, ImU32 color, const char* text, bool center = false) {
  ImGui::PushFont(nullptr, size);
  if (center) x -= ImGui::CalcTextSize(text).x / 2;
  ImGui::GetWindowDrawList()->AddText({x,y}, color, text);
  ImGui::PopFont();
}

// Orthographic camera shared by both poses. The long nose marks sensor +X.
// A fixed origin deliberately avoids implying a measured IMU position.
void Model(float x, float y, float scale, const Q& q, ImU32 color) {
  auto* d = ImGui::GetWindowDrawList();
  const V view = V(0.55, 0.64, 1).normalized();
  const V right = V::UnitY().cross(view).normalized(), up = view.cross(right);
  auto project = [&](const V& p) {
    return ImVec2(x + scale * right.dot(p), y - scale * up.dot(p));
  };
  for (int i = -3; i <= 3; ++i) {
    double a = i * 0.37;
    d->AddLine(project({a,0,-1.11}), project({a,0,1.11}), rule);
    d->AddLine(project({-1.11,0,a}), project({1.11,0,a}), rule);
  }
  // Draw visible faces of a sensor block, with different shades per axis.
  const V half(0.76,0.53,0.24);
  for (int i = 0; i < 3; ++i) {
    const int j = (i+1)%3, k = (i+2)%3;
    const V normal = q * V::Unit(i);
    const double side = normal.dot(view);
    const V c = normal * std::copysign(half[i], side);
    const V a = q * V::Unit(j) * half[j], b = q * V::Unit(k) * half[k];
    ImVec2 face[] = {project(c-a-b), project(c+a-b), project(c+a+b), project(c-a+b)};
    if (side < 0) std::swap(face[1], face[3]);
    ImVec4 shade = ImGui::ColorConvertU32ToFloat4(color);
    const float light = 0.34f + 0.18f*i + 0.14f*std::abs(side);
    shade.x *= light; shade.y *= light; shade.z *= light;
    d->AddConvexPolyFilled(face, 4, ImGui::ColorConvertFloat4ToU32(shade));
    d->AddPolyline(face, 4, color, 1.5f, ImDrawFlags_Closed);
  }
  for (int i = 0; i < 3; ++i) {
    const V axis = q * V::Unit(i);
    const auto tip = project(axis * (i == 0 ? 1.35 : 1.06));
    const ImU32 ink = i == 0 ? white : color;
    d->AddLine({x,y}, tip, ink, 2.5f);
    d->AddCircleFilled(tip, 4, ink);
    Label(tip.x+6, tip.y-9, 16, ink, i == 0 ? "X" : i == 1 ? "Y" : "Z");
  }
}

void Card(float x, float y, float w, float h, const std::string& id, const Track& t, bool replay) {
  auto* d = ImGui::GetWindowDrawList();
  d->AddRectFilled({x,y}, {x+w,y+h}, IM_COL32(20,30,47,255), 12);
  const bool stale = !replay && Clock::now() - t.received > std::chrono::milliseconds(500);
  const bool paired = !stale && t.comparing;
  Label(x+22,y+17,21,white,id.c_str());
  if (t.gyroMatrix && w > 490) Label(x+210,y+18,16,cyan,t.accel ? "Gyro + accel" : "Calibrated");
  char status[64];
  if (paired) std::snprintf(status,sizeof(status),"%.1f s aligned",t.last-t.start);
  else std::snprintf(status,sizeof(status),"%s", stale ? "Signal lost" :
      !t.filter.ready ? "Hold still" : t.firstReference && !t.aligned ? "Settling" : "IMU only");
  Label(x+w-105,y+18,17,paired ? cyan : gray,status,true);
  d->AddLine({x+20,y+52},{x+w-20,y+52},rule);
  Label(x+w*.25f,y+65,17,cyan,t.assist ? "Assisted" : !stale && t.filter.VibrationHold() ? "IMU  ·  Gyro only" :
        !stale && t.filter.Learning() ? "IMU  ·  Rest detected" : "IMU",true);
  Label(x+w*.75f,y+65,17,gold,"Lighthouse",true);
  float mid = y+h/2+12, size = std::min(w/7.5f,(h-150)/3.2f);
  if (!stale && t.filter.ready)
    Model(x+w*.25f,mid,size,paired ? (t.assist ? t.assisted : t.matched) : t.calibration.Correction()*t.alignment*t.filter.attitude,cyan);
  else Label(x+w*.25f,mid,17,gray,stale ? "No samples" : "Calibrating",true);
  if (paired) Model(x+w*.75f,mid,size,t.optical,gold);
  else Label(x+w*.75f,mid,17,gray,!stale && t.firstReference && !t.aligned ?
             "Aligning..." : "No comparison",true);
  d->AddLine({x+20,y+h-55},{x+w-20,y+h-55},rule);
  char metric[96] = "Waiting for a shared pose";
  if (paired) std::snprintf(metric,sizeof(metric),"Angle  %.2f°     Yaw  %+.2f°",t.angle,t.yaw);
  if (paired && t.assist) std::snprintf(metric,sizeof(metric),"IMU  %.2f°    Assisted  %.2f°",t.angle,t.assistedAngle);
  Label(x+w/2,y+h-39,19,paired ? white : gray,metric,true);
}
}  // namespace

void Comparison::Draw(bool replay) {
  const auto display = ImGui::GetIO().DisplaySize;
  ImGui::SetNextWindowPos({0,0});
  ImGui::SetNextWindowSize(display);
  ImGui::Begin("Orientation",nullptr,ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground);
  Label(26,21,26,white,"Orientation");
  Label(210,27,16,gray,replay ? "REPLAY" : "LIVE");
  if (display.x > 710) Label(310,27,16,gray,motionBias ? "Motion bias" : adaptive ? "Auto gyro bias" : "Fixed gyro bias");
  if (splitTilt && display.x > 850) Label(490,27,16,cyan,"Split tilt");
  if (adaptiveAccel && display.x > 850) Label(490,27,16,cyan,"Adaptive accel");
  ImGui::SetCursorPos({std::max(300.f,display.x-198),16});
  ImGui::PushFont(nullptr,17);
  bool reset = ImGui::Button("Realign all",{162,36});
  ImGui::PopFont();
  if (ImGui::IsItemHovered()) ImGui::SetTooltip("Use the next valid pair as zero. Gyro bias stays fixed.");
  std::map<std::string, Track> copy;
  {
    std::lock_guard lock(mutex);
    if (reset) for (auto& [id,t] : tracks) t.Reset(true);
    copy = tracks;
  }
  ImGui::SetCursorPos({12,68});
  ImGui::BeginChild("Trackers");
  if (copy.empty()) ImGui::TextUnformatted("Waiting for IMU data. Leave trackers still for three seconds.");
  int cols = display.x >= 1000 && copy.size() > 1 ? 2 : 1;
  int rows = std::max(1,(int(copy.size())+cols-1)/cols);
  float w = ImGui::GetContentRegionAvail().x/cols, h = std::max(330.f,ImGui::GetContentRegionAvail().y/rows);
  auto origin = ImGui::GetCursorScreenPos();
  int i = 0;
  for (const auto& [id,t] : copy) {
    Card(origin.x+6+(i%cols)*w,origin.y+6+(i/cols)*h,w-12,h-12,id,t,replay);
    ++i;
  }
  ImGui::Dummy({0,rows*h});
  ImGui::EndChild();
  ImGui::End();
}
}  // namespace imu
