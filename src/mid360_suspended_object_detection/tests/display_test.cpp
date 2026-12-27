#include "scan_core.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace scan_web;
void check(bool value) {if (!value) throw std::runtime_error("display invariant failed");}
int main() {
  Config c;
  c.min_x = -1; c.max_x = 1; c.min_y = -1; c.max_y = 1;
  const std::vector<Point> points{{-1,-1},{-1,-1},{1,1},{0,0},{2.01,2.01},{2.02,2.02},
    {-2.01,-2.01},{-2.02,-2.02},{-1.99,-1.99}};
  const auto shown = display_points(points, c, .1);
  check(shown.size() == 7 && shown[0] == points[0] && shown[1] == points[1]);
  check(display_points(points, c, 0) == points);
  for (double size : {-1., std::numeric_limits<double>::infinity()}) {
    bool rejected = false;
    try {display_points(points, c, size);} catch (const std::invalid_argument &) {rejected = true;}
    check(rejected);
  }
  auto envelope = json::parse(R"({"channel":"ros","op":"publish","topic":"/scan","msg":[{"rame_id":"/scan4_link","scan":[1000,1000,1100,0],"angle_start":0,"increment":0.01,"range_min":0.03,"range_max":30,"timeoutSec":0}]})");
  auto packet = parse_packet(envelope, "scan4_link");
  check(packet && parse_packet(envelope, "/scan4_link") && !parse_packet(envelope, "scan_link"));
  Service service(c, "ws://test:1", "scan4_link");
  service.accept(*packet); service.process();
  std::string version;
  auto first = json::parse(service.event_text(version)).as_object();
  check(first.contains("points"));
  const auto full = json::parse(service.state_text()).as_object();
  check(first.at("valid_count") == full.at("valid_count") && first.at("objects") == full.at("objects"));
  auto delta = json::parse(service.event_text(version)).as_object();
  check(!delta.contains("points"));
  std::string reconnect;
  check(json::parse(service.event_text(reconnect)).as_object().contains("points"));
  service.update(json::object{{"max_x", 2}});
  check(json::parse(service.event_text(version)).as_object().at("points").as_array().empty());
  service.process();
  auto changed = json::parse(service.event_text(version)).as_object();
  check(changed.at("points").as_array().size() == 3);
  service.fail("test disconnect");
  auto failed = json::parse(service.event_text(version)).as_object();
  check(failed.at("points").as_array().empty() && failed.at("largest_obstacle").is_null());
  std::cout << "display and event snapshots passed\n";
}
