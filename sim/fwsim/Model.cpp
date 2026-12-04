#include "Model.h"
#include <Arduino_APDS9960.h>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <sstream>

namespace fwsim {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();

double dist(Vec2 a, Vec2 b) { return std::hypot(a.x - b.x, a.y - b.y); }
double segmentDistance(Vec2 p, Vec2 a, Vec2 b) {
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  double t = len2 > 0 ? ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2 : 0.0;
  t = std::max(0.0, std::min(1.0, t));
  return dist(p, Vec2{a.x + t * dx, a.y + t * dy});
}
// Ray o + t*d (|d| = 1) against segment ab; returns t or +inf.
double raySegment(Vec2 o, Vec2 d, Vec2 a, Vec2 b) {
  const double ex = b.x - a.x, ey = b.y - a.y;
  const double den = d.x * ey - d.y * ex;
  if (std::abs(den) < 1e-12) return kInf;
  const double ax = a.x - o.x, ay = a.y - o.y;
  const double t = (ax * ey - ay * ex) / den;
  const double s = (ax * d.y - ay * d.x) / den;
  return (t >= 0 && s >= 0 && s <= 1) ? t : kInf;
}
double rayCircle(Vec2 o, Vec2 d, Vec2 c, double r) {
  const double fx = o.x - c.x, fy = o.y - c.y;
  const double b = fx * d.x + fy * d.y;
  const double cc = fx * fx + fy * fy - r * r;
  const double disc = b * b - cc;
  if (disc < 0) return kInf;
  const double s = std::sqrt(disc);
  const double t1 = -b - s, t2 = -b + s;
  if (t1 >= 0) return t1;
  if (t2 >= 0) return 0.0;  // origin inside
  return kInf;
}

// ------------------------------------------------------- tiny file parser ---
struct Statement {
  std::string file;
  int line = 0;
  std::vector<std::string> words;          // positional
  std::map<std::string, std::string> kv;   // key=value
  std::string where() const { return file + ":" + std::to_string(line) + ": "; }
  [[noreturn]] void fail(const std::string& m) const { throw std::runtime_error(where() + m); }
  double num(size_t i) const {
    if (i >= words.size()) fail("expected a number after '" + words[0] + "'");
    return parseNumber(words[i]);
  }
  double num(const std::string& key, double fallback) const {
    auto it = kv.find(key);
    return it == kv.end() ? fallback : parseNumber(it->second);
  }
  int pin(const std::string& key, bool required) const {
    auto it = kv.find(key);
    if (it == kv.end()) {
      if (required) fail("missing " + key + "=<pin>");
      return -1;
    }
    const int p = parsePin(it->second);
    if (p < 0) fail("unknown pin '" + it->second + "'");
    return p;
  }
  bool flag(const std::string& name) const {
    return std::find(words.begin(), words.end(), name) != words.end();
  }
  double parseNumber(const std::string& s) const {
    char* end = nullptr;
    const double v = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0' || !std::isfinite(v)) fail("not a number: '" + s + "'");
    return v;
  }
};

std::vector<Statement> readStatements(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open " + path);
  std::vector<Statement> out;
  std::string text;
  int number = 0;
  while (std::getline(in, text)) {
    ++number;
    const auto hash = text.find('#');
    if (hash != std::string::npos) text.erase(hash);
    std::istringstream words(text);
    Statement st;
    st.file = path;
    st.line = number;
    std::string w;
    while (words >> w) {
      const auto eq = w.find('=');
      if (eq != std::string::npos && eq > 0) st.kv[w.substr(0, eq)] = w.substr(eq + 1);
      else st.words.push_back(w);
    }
    if (!st.words.empty()) out.push_back(st);
  }
  return out;
}
}  // namespace

int parsePin(const std::string& text) {
  static const std::map<std::string, int> named = {
      {"LED_BUILTIN", 13}, {"LEDR", 22}, {"LEDG", 23}, {"LEDB", 24}, {"LED_PWR", 25}};
  auto it = named.find(text);
  if (it != named.end()) return it->second;
  if (text.size() >= 2 && (text[0] == 'D' || text[0] == 'A')) {
    char* end = nullptr;
    const long n = std::strtol(text.c_str() + 1, &end, 10);
    if (*end == '\0' && n >= 0) {
      if (text[0] == 'D' && n <= 13) return static_cast<int>(n);
      if (text[0] == 'A' && n <= 7) return static_cast<int>(14 + n);
    }
    return -1;
  }
  if (text.size() == 4 && text.compare(0, 3, "MUX") == 0 && text[3] >= '0' && text[3] <= '7')
    return kMuxPinBase + (text[3] - '0');
  char* end = nullptr;
  const long n = std::strtol(text.c_str(), &end, 10);
  return (end != text.c_str() && *end == '\0' && n >= 0 && n < kMaxPins) ? static_cast<int>(n) : -1;
}

// ----------------------------------------------------------------- world ---
World World::load(const std::string& path) {
  World w;
  w.source = path;
  for (const auto& st : readStatements(path)) {
    const std::string& cmd = st.words[0];
    if (cmd == "size") {
      w.width = st.num(1);
      w.height = st.num(2);
    } else if (cmd == "start") {
      w.start = Pose2{st.num(1), st.num(2), st.num(3) * kPi / 180.0};
    } else if (cmd == "line") {
      Line l;
      l.width = st.num(1);
      if (st.words.size() < 6 || st.words.size() % 2 != 0)
        st.fail("line WIDTH x1 y1 x2 y2 [...] needs at least two points");
      for (size_t i = 2; i + 1 < st.words.size(); i += 2) l.pts.push_back(Vec2{st.num(i), st.num(i + 1)});
      w.lines.push_back(l);
    } else if (cmd == "stadium") {
      // Closed oval: two straights joined by semicircles, centred at (cx, cy).
      const double cx = st.num(1), cy = st.num(2), straight = st.num(3), r = st.num(4);
      Line l;
      l.width = st.num(5);
      const int arcSegments = 48;
      const double h = straight / 2.0;
      l.pts.push_back(Vec2{cx - h, cy - r});
      l.pts.push_back(Vec2{cx + h, cy - r});
      for (int i = 1; i <= arcSegments; ++i) {
        const double a = -kPi / 2 + kPi * i / arcSegments;
        l.pts.push_back(Vec2{cx + h + r * std::cos(a), cy + r * std::sin(a)});
      }
      l.pts.push_back(Vec2{cx - h, cy + r});
      for (int i = 1; i <= arcSegments; ++i) {
        const double a = kPi / 2 + kPi * i / arcSegments;
        l.pts.push_back(Vec2{cx - h + r * std::cos(a), cy + r * std::sin(a)});
      }
      w.lines.push_back(l);
    } else if (cmd == "box") {
      Box b{Vec2{std::min(st.num(1), st.num(3)), std::min(st.num(2), st.num(4))},
            Vec2{std::max(st.num(1), st.num(3)), std::max(st.num(2), st.num(4))},
            st.words.size() > 5 ? st.words[5] : "box"};
      w.boxes.push_back(b);
    } else if (cmd == "circle") {
      w.circles.push_back(Circle{Vec2{st.num(1), st.num(2)}, st.num(3),
                                 st.words.size() > 4 ? st.words[4] : "circle"});
    } else if (cmd == "wall") {
      w.walls.push_back(Wall{Vec2{st.num(1), st.num(2)}, Vec2{st.num(3), st.num(4)},
                             st.words.size() > 5 ? st.words[5] : "wall"});
    } else if (cmd == "border") {
      const Vec2 c[4] = {{0, 0}, {w.width, 0}, {w.width, w.height}, {0, w.height}};
      for (int i = 0; i < 4; ++i) w.walls.push_back(Wall{c[i], c[(i + 1) % 4], "border"});
    } else if (cmd == "ambient") {
      w.ambient = st.num(1);
    } else if (cmd == "heat") {
      Heat h{Vec2{st.num(1), st.num(2)}, st.num(3), st.num(4), st.words.size() > 5 ? st.words[5] : "heat"};
      if (h.radius <= 0) st.fail("heat radius must be positive");
      w.heat.push_back(h);
    } else if (cmd == "rounded_border") {
      // Walls around the floor with rounded corners of radius R.
      const double r = std::max(0.0, std::min(st.num(1), std::min(w.width, w.height) / 2));
      const Vec2 centres[4] = {{w.width - r, r}, {w.width - r, w.height - r}, {r, w.height - r}, {r, r}};
      const int arcSegments = 12;
      std::vector<Vec2> loop;
      for (int corner = 0; corner < 4; ++corner)
        for (int i = 0; i <= arcSegments; ++i) {
          const double a = -kPi / 2 + kPi / 2 * corner + kPi / 2 * i / arcSegments;
          loop.push_back(Vec2{centres[corner].x + r * std::cos(a), centres[corner].y + r * std::sin(a)});
        }
      for (size_t i = 0; i < loop.size(); ++i)
        w.walls.push_back(Wall{loop[i], loop[(i + 1) % loop.size()], "border"});
    } else {
      st.fail("unknown world command '" + cmd + "'");
    }
  }
  return w;
}

double World::lineCentreDistance(Vec2 p) const {
  double best = kInf;
  for (const auto& l : lines)
    for (size_t i = 0; i + 1 < l.pts.size(); ++i)
      best = std::min(best, segmentDistance(p, l.pts[i], l.pts[i + 1]));
  return best;
}

double World::lineCoverage(Vec2 p, double spot) const {
  double best = 0.0;
  for (const auto& l : lines) {
    double d = kInf;
    for (size_t i = 0; i + 1 < l.pts.size(); ++i) d = std::min(d, segmentDistance(p, l.pts[i], l.pts[i + 1]));
    // Linear transition while the spot straddles the tape edge.
    const double edge = l.width / 2.0;
    const double c = spot > 0 ? (edge + spot - d) / (2.0 * spot) : (d <= edge ? 1.0 : 0.0);
    best = std::max(best, std::max(0.0, std::min(1.0, c)));
  }
  return best;
}

double World::raycast(Vec2 o, double yaw, double maxRange) const {
  const Vec2 d{std::cos(yaw), std::sin(yaw)};
  double best = kInf;
  for (const auto& w : walls) best = std::min(best, raySegment(o, d, w.a, w.b));
  for (const auto& b : boxes) {
    const Vec2 c[4] = {b.lo, {b.hi.x, b.lo.y}, b.hi, {b.lo.x, b.hi.y}};
    for (int i = 0; i < 4; ++i) best = std::min(best, raySegment(o, d, c[i], c[(i + 1) % 4]));
  }
  for (const auto& c : circles) best = std::min(best, rayCircle(o, d, c.c, c.r));
  return best <= maxRange ? best : kInf;
}

bool World::collides(Vec2 p, double r, std::string* what) const {
  for (const auto& b : boxes) {
    const double cx = std::max(b.lo.x, std::min(p.x, b.hi.x));
    const double cy = std::max(b.lo.y, std::min(p.y, b.hi.y));
    if (std::hypot(p.x - cx, p.y - cy) < r) { if (what) *what = b.name; return true; }
  }
  for (const auto& c : circles)
    if (dist(p, c.c) < r + c.r) { if (what) *what = c.name; return true; }
  for (const auto& w : walls)
    if (segmentDistance(p, w.a, w.b) < r) { if (what) *what = w.name; return true; }
  return false;
}

namespace {
double pointBox(Vec2 p, const World::Box& b) {
  return std::hypot(std::max({0., b.lo.x-p.x, p.x-b.hi.x}),
                    std::max({0., b.lo.y-p.y, p.y-b.hi.y}));
}

// A crossing segment can have both endpoints outside. Clip it to the box
// before testing vertex-to-edge distances for the disjoint case.
double segmentBox(Vec2 a, Vec2 b, const World::Box& box) {
  double enter=0, leave=1;
  const auto clip = [&](double x, double dx, double lo, double hi) {
    if (dx == 0) return x >= lo && x <= hi;
    double t0=(lo-x)/dx, t1=(hi-x)/dx;
    if (t0 > t1) std::swap(t0,t1);
    enter=std::max(enter,t0);
    leave=std::min(leave,t1);
    return enter <= leave;
  };
  if (clip(a.x,b.x-a.x,box.lo.x,box.hi.x) && clip(a.y,b.y-a.y,box.lo.y,box.hi.y)) return 0;
  double gap=std::min(pointBox(a,box),pointBox(b,box));
  for (double x : {box.lo.x,box.hi.x})
    for (double y : {box.lo.y,box.hi.y})
      gap=std::min(gap,segmentDistance({x,y},a,b));
  return gap;
}
}  // namespace

bool Vehicle::contact(Pose2 p, std::string& what) {
  const double c=std::cos(p.yaw), s=std::sin(p.yaw);
  const Vec2 centre{p.x+cfg.bodyOffset*c,p.y+cfg.bodyOffset*s};
  if (cfg.footprint.empty()) return world.collides(centre,cfg.bodyRadius,&what);
  const auto local=[&](Vec2 q) -> Vec2 {
    return {(q.x-p.x)*c+(q.y-p.y)*s, (q.y-p.y)*c-(q.x-p.x)*s};
  };
  bool hit=false;
  for (const auto& cone : world.circles) {
    if (dist(centre,cone.c) > cfg.bodyRadius+cone.r+std::max(0.,minCone)) continue;
    for (const auto& box : cfg.footprint) {
      const double gap=pointBox(local(cone.c),box)-cone.r;
      minCone=std::min(minCone,gap);
      if (gap <= 0) { what=cone.name; hit=true; }
    }
  }
  for (const auto& wall : world.walls) {
    // Reject distant wall segments with an axis-aligned bound. This cannot
    // skip a contact or a smaller gap than the best value already recorded.
    const double bound=cfg.bodyRadius+minWall;
    if (std::min(wall.a.x,wall.b.x)>centre.x+bound || std::max(wall.a.x,wall.b.x)<centre.x-bound ||
        std::min(wall.a.y,wall.b.y)>centre.y+bound || std::max(wall.a.y,wall.b.y)<centre.y-bound) continue;
    const auto a=local(wall.a), b=local(wall.b);
    for (const auto& box : cfg.footprint) {
      const double gap=segmentBox(a,b,box);
      minWall=std::min(minWall,gap);
      if (gap <= 0) { what=wall.name; hit=true; }
    }
  }
  // Preserve conservative contact for worlds containing filled rectangles.
  for (const auto& box : world.boxes)
    if (pointBox(centre,box) <= cfg.bodyRadius) { what=box.name; hit=true; }
  return hit;
}

double World::temperature(Vec2 p) const {
  double t = ambient;
  for (const auto& h : heat) {
    const double d = dist(p, h.c) / h.radius;
    t += h.delta * std::exp(-d * d);
  }
  return t;
}

double World::lineLength() const {
  double total = 0;
  for (const auto& l : lines)
    for (size_t i = 0; i + 1 < l.pts.size(); ++i) total += dist(l.pts[i], l.pts[i + 1]);
  return total;
}

// --------------------------------------------------------- vehicle config ---
VehicleConfig VehicleConfig::load(const std::string& path) {
  VehicleConfig v;
  v.source = path;
  auto side = [](const Statement& st) -> int {
    if (st.words.size() < 2 || (st.words[1] != "left" && st.words[1] != "right"))
      st.fail("expected 'left' or 'right' after '" + st.words[0] + "'");
    return st.words[1] == "left" ? 0 : 1;
  };
  for (const auto& st : readStatements(path)) {
    const std::string& cmd = st.words[0];
    if (cmd == "track_width") v.trackWidth = st.num(1);
    else if (cmd == "wheel_width") v.wheelWidth = st.num(1);
    else if (cmd == "wheel_radius") v.wheelRadius = st.num(1);
    else if (cmd == "body_box") {
      const double lo = st.num(1), hi = st.num(2), y = st.num(3);
      if (!(lo < hi && y > 0)) st.fail("body_box needs xmin xmax positive_half_width");
      v.footprint.push_back({{lo,-y},{hi,y},"body"});
    }
    else if (cmd == "body_radius") v.bodyRadius = st.num(1);
    else if (cmd == "body_offset") v.bodyOffset = st.num(1);
    else if (cmd == "nose_down_deg") {
      const double deg = st.num(1);
      if (std::abs(deg) >= 90) st.fail("nose_down_deg must be between -90 and 90 degrees");
      v.noseDown = deg * kPi / 180.0;
    } else if (cmd == "body_plan") {
      if (st.words.size() != 6) st.fail("body_plan needs PNG xmin ymin xmax ymax (m)");
      v.plan.lo = Vec2{st.num(2), st.num(3)};
      v.plan.hi = Vec2{st.num(4), st.num(5)};
      if (v.plan.hi.x <= v.plan.lo.x || v.plan.hi.y <= v.plan.lo.y) st.fail("empty body_plan bounds");
      const auto imagePath = std::filesystem::path(path).parent_path() / st.words[1];
      std::ifstream image(imagePath, std::ios::binary);
      if (!image) st.fail("cannot open body_plan " + imagePath.string());
      v.plan.png.assign(std::istreambuf_iterator<char>(image), std::istreambuf_iterator<char>());
      if (v.plan.png.compare(0, 8, "\x89PNG\r\n\x1a\n") != 0) st.fail("body_plan requires a PNG");
    } else if (cmd == "motor_max_speed") v.maxWheelSpeed = st.num(1);
    else if (cmd == "motor_time_constant") v.timeConstant = st.num(1);
    else if (cmd == "motor_deadband") v.deadband = st.num(1);
    else if (cmd == "nominal_voltage") v.nominalVolts = st.num(1);
    else if (cmd == "wheel_scale") (side(st) == 0 ? v.leftScale : v.rightScale) = st.num(2);
    else if (cmd == "gyro") {
      v.gyroBiasDps = st.num("bias", 0.0);
      v.gyroNoiseDps = st.num("noise", 0.0);
    } else if (cmd == "motor") {
      MotorConfig& m = side(st) == 0 ? v.left : v.right;
      if (st.words.size() < 3) st.fail("motor SIDE DRIVER pins... (driver: pwm_dir, in_in, en_in_in)");
      const std::string& driver = st.words[2];
      if (driver == "pwm_dir") {
        m.driver = Driver::PwmDir;
        m.pwm = st.pin("pwm", true);
        m.dir = st.pin("dir", true);
      } else if (driver == "in_in") {
        m.driver = Driver::InIn;
        m.in1 = st.pin("in1", true);
        m.in2 = st.pin("in2", true);
      } else if (driver == "en_in_in") {
        m.driver = Driver::EnInIn;
        m.en = st.pin("en", true);
        m.in1 = st.pin("in1", true);
        m.in2 = st.pin("in2", true);
      } else {
        st.fail("unknown motor driver '" + driver + "' (pwm_dir, in_in, en_in_in)");
      }
      m.sleep = st.pin("sleep", false);
      m.invert = st.flag("invert");
    } else if (cmd == "dc_motor") {
      DcMotorParams& m = side(st) == 0 ? v.dcLeft : v.dcRight;
      m.w0 = st.num("w0", m.w0);
      m.tau = st.num("tau", m.tau);
      m.beta = st.num("beta", m.beta);
      m.f = st.num("f", m.f);
      m.fs = st.num("fs", m.f);
      m.fastExp = st.num("n", m.fastExp);
      m.fastOffset = st.num("u0", m.fastOffset);
      if (m.w0 <= 0 || m.tau <= 0) st.fail("dc_motor needs w0 > 0 and tau > 0");
      v.dcMotors = true;
    } else if (cmd == "floor_load") {
      v.floorRoll = st.num("roll", 0.0);
      v.floorScrub = st.num("scrub", 0.0);
    } else if (cmd == "wheels_lifted") {
      v.lifted = true;
    } else if (cmd == "encoder") {
      EncoderConfig& e = side(st) == 0 ? v.encLeft : v.encRight;
      e.a = st.pin("a", true);
      e.b = st.pin("b", false);
      e.ppr = st.num("ppr", 0);
      if (e.ppr <= 0) st.fail("encoder needs ppr=<pulses per wheel revolution on channel A>");
      e.invert = st.flag("invert");
    } else if (cmd == "line_sensor") {
      LineSensorConfig s;
      s.name = st.words.size() > 1 ? st.words[1] : "line" + std::to_string(v.lineSensors.size());
      s.pin = st.pin("pin", true);
      s.analog = !st.flag("digital");
      s.x = st.num("x", 0);
      s.y = st.num("y", 0);
      s.onVolts = st.num("on", s.onVolts);
      s.offVolts = st.num("off", s.offVolts);
      s.onLevel = static_cast<int>(st.num("on_level", 1));
      s.spot = st.num("spot", s.spot);
      s.darkVolts = st.num("dark", s.darkVolts);
      v.lineSensors.push_back(s);
    } else if (cmd == "ultrasonic" || cmd == "ir_distance" || cmd == "ir_proximity" ||
               cmd == "ir_reflect") {
      DistanceConfig d;
      d.kind = cmd == "ultrasonic"     ? DistanceConfig::Ultrasonic
               : cmd == "ir_distance"  ? DistanceConfig::AnalogIR
               : cmd == "ir_proximity" ? DistanceConfig::IRProximity
                                       : DistanceConfig::IRReflect;
      d.name = st.words.size() > 1 ? st.words[1] : cmd;
      if (d.kind == DistanceConfig::Ultrasonic) {
        d.trig = st.pin("trig", true);
        d.echo = st.pin("echo", true);
      } else if (d.kind == DistanceConfig::AnalogIR) {
        d.pin = st.pin("pin", true);
        d.minRange = 0.10;
        d.maxRange = 0.80;
      } else if (d.kind == DistanceConfig::IRReflect) {
        d.pin = st.pin("pin", true);
        d.minRange = 0.0;
        d.fullRange = st.num("full", 0.05);
        d.maxRange = st.num("max", 0.12);
        d.noise = 0.003;
        d.halfFov = st.num("fov_deg", 20) * kPi / 360.0;
        d.darkVolts = st.num("dark", d.darkVolts);
        d.nearVolts = st.num("near", d.nearVolts);
        if (d.maxRange <= d.fullRange) st.fail("ir_reflect needs max > full");
      } else {
        d.pin = st.pin("pin", true);
        d.minRange = 0.0;
        d.maxRange = st.num("range", 0.08);
        d.noise = 0.003;
        d.halfFov = st.num("fov_deg", 20) * kPi / 360.0;
        d.onLevel = static_cast<int>(st.num("on_level", 0));
      }
      d.x = st.num("x", 0);
      d.y = st.num("y", 0);
      d.yaw = st.num("yaw_deg", 0) * kPi / 180.0;
      d.minRange = st.num("min", d.minRange);
      d.maxRange = st.num("max", d.maxRange);
      d.noise = st.num("noise", d.noise);
      v.distance.push_back(d);
    } else if (cmd == "mux") {
      v.mux.s0 = st.pin("s0", true);
      v.mux.s1 = st.pin("s1", true);
      v.mux.s2 = st.pin("s2", true);
      v.mux.out = st.pin("out", true);
    } else if (cmd == "latch") {
      v.latch.arm = st.pin("arm", true);
      v.latch.q = st.pin("q", false);
      v.latch.minVolts = st.num("min_volts", 0.0);
    } else if (cmd == "ir_enable") {
      v.irEnable = st.pin("pin", true);
    } else if (cmd == "input") {
      v.fixedInputs.push_back(FixedInput{st.pin("pin", true), st.num("volts", 3.3)});
    } else if (cmd == "temperature") {
      v.tempTau = st.num("tau", v.tempTau);
      v.tempNoise = st.num("noise", v.tempNoise);
      v.tempOffset = st.num("offset", v.tempOffset);
      if (v.tempTau <= 0) st.fail("temperature tau must be positive (seconds)");
    } else if (cmd == "battery") {
      v.battery.pin = st.pin("pin", false);
      v.battery.divider = st.num("divider", v.battery.divider);
      v.battery.volts = st.num("volts", v.battery.volts);
      v.battery.drainPerMinute = st.num("drain_per_min", 0.0);
    } else {
      st.fail("unknown vehicle command '" + cmd + "'");
    }
  }
  if (v.trackWidth <= 0 || v.wheelRadius <= 0 || v.maxWheelSpeed <= 0 || v.timeConstant <= 0)
    throw std::runtime_error(path + ": geometry and motor parameters must be positive");
  // A line probe aimed along chassis -z hits the floor at this x regardless
  // of its height along that ray. Obstacle beam origins are specified in plan.
  for (const auto& b : v.footprint)
    if (std::max(std::hypot(b.lo.x-v.bodyOffset,b.lo.y),std::hypot(b.hi.x-v.bodyOffset,b.hi.y)) > v.bodyRadius)
      throw std::runtime_error("body_radius must enclose every body_box");
  for (auto& sensor : v.lineSensors)
    sensor.x = (sensor.x - v.wheelRadius * std::sin(v.noseDown)) / std::cos(v.noseDown);
  return v;
}

// ------------------------------------------------------------ ScriptedIO ---
bool ScriptedIO::gestureDue(Board& b) {
  for (const auto& g : gestures)
    if (g.first <= b.now()) return true;
  return false;
}
int ScriptedIO::takeGesture(Board& b) {
  for (auto it = gestures.begin(); it != gestures.end(); ++it)
    if (it->first <= b.now()) {
      const int g = it->second;
      gestures.erase(it);
      return g;
    }
  return GESTURE_NONE;
}
Vec2 ScriptedIO::tiltAt(uint64_t t) const {
  if (tilt.empty()) return Vec2{0, 0};
  if (t <= tilt.front().first) return tilt.front().second;
  for (size_t i = 1; i < tilt.size(); ++i)
    if (t <= tilt[i].first) {
      const auto& a = tilt[i - 1];
      const auto& b = tilt[i];
      const double f = b.first == a.first ? 1.0
                       : static_cast<double>(t - a.first) / static_cast<double>(b.first - a.first);
      return Vec2{a.second.x + f * (b.second.x - a.second.x),
                  a.second.y + f * (b.second.y - a.second.y)};
    }
  return tilt.back().second;
}
ImuSample ScriptedIO::imu(Board& b) {
  // roll > 0: right edge down; pitch > 0: front edge down. Board flat = (0,0,1) g.
  const uint64_t t = b.now();
  const Vec2 a = tiltAt(t);
  const Vec2 before = tiltAt(t >= 10000 ? t - 10000 : 0);
  const double roll = a.x * kPi / 180.0, pitch = a.y * kPi / 180.0;
  ImuSample s;
  s.ax = static_cast<float>(-std::sin(pitch));
  s.ay = static_cast<float>(std::sin(roll) * std::cos(pitch));
  s.az = static_cast<float>(std::cos(roll) * std::cos(pitch));
  s.gx = static_cast<float>((a.x - before.x) / 0.01);
  s.gy = static_cast<float>((a.y - before.y) / 0.01);
  s.gz = 0;
  return s;
}

// --------------------------------------------------------------- vehicle ---
Vehicle::Vehicle(const VehicleConfig& config, const World& w)
    : cfg(config), world(w), pose(w.start), batteryVolts(config.battery.volts),
      sensedTemp(w.temperature(Vec2{w.start.x, w.start.y})) {
  trigRise.assign(cfg.distance.size(), kNever);
  trigFall.assign(cfg.distance.size(), kNever);
}

double Vehicle::motorCommand(const MotorConfig& m) const {
  if (!board || !board->started || board->poweredOff) return 0.0;
  const Board& b = *board;
  auto level = [&](int pin) { return b.outputFraction(pin) > 0.5 ? 1.0 : 0.0; };
  double u = 0.0;
  // A driver with a sleep pin is off until the sketch drives that pin HIGH
  // (the DRV8833 pulls nSLEEP low internally).
  if (m.sleep >= 0 && level(m.sleep) < 1.0) return 0.0;
  if (cfg.latch.arm >= 0 && m.sleep == cfg.latch.arm && !latchQ) return 0.0;
  switch (m.driver) {
    case Driver::None: return 0.0;
    case Driver::PwmDir: u = b.outputFraction(m.pwm) * (level(m.dir) > 0 ? 1.0 : -1.0); break;
    case Driver::InIn: u = b.outputFraction(m.in1) - b.outputFraction(m.in2); break;
    case Driver::EnInIn: u = b.outputFraction(m.en) * (level(m.in1) - level(m.in2)); break;
  }
  return m.invert ? -u : u;
}

Decay Vehicle::motorDrive(const MotorConfig& m, double& u) const {
  u = 0.0;
  if (!board || !board->started || board->poweredOff) return Decay::Coast;
  const Board& b = *board;
  if (m.sleep >= 0 && b.outputFraction(m.sleep) <= 0.5) return Decay::Coast;
  if (cfg.latch.arm >= 0 && m.sleep == cfg.latch.arm && !latchQ) return Decay::Coast;
  if (m.driver != Driver::InIn) return Decay::Coast;
  return inInDecay(b.outputFraction(m.in1), b.outputFraction(m.in2), u);
}

void Vehicle::encoderEdges(const EncoderConfig& e, long long& index, double theta, uint64_t t0) {
  if (e.a < 0 || e.ppr <= 0) return;
  const double sign = e.invert ? -1.0 : 1.0;
  const long long target = static_cast<long long>(std::floor(sign * theta * 4.0 * e.ppr / (2.0 * kPi)));
  const long long steps = std::llabs(target - index);
  if (steps == 0) return;
  const long long dir = target > index ? 1 : -1;
  for (long long k = 1; k <= steps; ++k) {
    index += dir;
    const int m = static_cast<int>(((index % 4) + 4) % 4);
    const int a = (m == 1 || m == 2) ? 1 : 0;
    const int bl = (m == 2 || m == 3) ? 1 : 0;
    const uint64_t t = t0 + static_cast<uint64_t>(stepUs * k / (steps + 1));
    if (board && board->started && !board->poweredOff) {
      board->setInputLevel(e.a, a, t);
      if (e.b >= 0) board->setInputLevel(e.b, bl, t);
    }
  }
}

void Vehicle::step() {
  const double dt = stepUs / 1e6;
  dutyL = motorCommand(cfg.left);
  dutyR = motorCommand(cfg.right);
  const double supply = cfg.nominalVolts > 0 ? batteryVolts / cfg.nominalVolts : 1.0;
  const double alpha = std::min(1.0, dt / cfg.timeConstant);
  auto target = [&](double u) {
    u = std::max(-1.0, std::min(1.0, u));
    return std::abs(u) < cfg.deadband ? 0.0 : u * cfg.maxWheelSpeed * supply;
  };
  if (cfg.dcMotors) {
    double uL = 0, uR = 0;
    const Decay modeL = motorDead[0] ? Decay::Coast : motorDrive(cfg.left, uL);
    const Decay modeR = motorDead[1] ? Decay::Coast : motorDrive(cfg.right, uR);
    const double sL = cfg.left.invert ? -1.0 : 1.0, sR = cfg.right.invert ? -1.0 : 1.0;
    double load = 0.0;
    if (!cfg.lifted) load = cfg.floorRoll + ((sL * uL) * (sR * uR) < 0 ? cfg.floorScrub : 0.0);
    omegaL = sL * dcMotorStep(cfg.dcLeft, sL * omegaL, uL, modeL, load, dt);
    omegaR = sR * dcMotorStep(cfg.dcRight, sR * omegaR, uR, modeR, load, dt);
  } else {
    omegaL += (target(dutyL) - omegaL) * alpha;
    omegaR += (target(dutyR) - omegaR) * alpha;
  }
  const uint64_t t0 = timeUs;
  thetaL += omegaL * dt;
  thetaR += omegaR * dt;
  if (!encoderDead[0]) encoderEdges(cfg.encLeft, encIndexL, thetaL, t0);
  if (!encoderDead[1]) encoderEdges(cfg.encRight, encIndexR, thetaR, t0);

  const double lift = cfg.lifted ? 0.0 : 1.0;
  const double dl = lift * omegaL * dt * cfg.wheelRadius * cfg.leftScale;
  const double dr = lift * omegaR * dt * cfg.wheelRadius * cfg.rightScale;
  const double ds = (dl + dr) / 2.0, dyaw = (dr - dl) / cfg.trackWidth;
  Pose2 next = pose;
  const double half = dyaw / 2.0;
  const double sinc = std::abs(half) < 1e-9 ? 1.0 : std::sin(half) / half;
  next.x += ds * sinc * std::cos(pose.yaw + half);
  next.y += ds * sinc * std::sin(pose.yaw + half);
  next.yaw += dyaw;
  std::string what;
  const bool hit = contact(next, what);
  const double previousSpeed = speed;
  if (hit) {
    // Body blocked: wheels slip, chassis keeps its position but may rotate.
    next.x = pose.x;
    next.y = pose.y;
    if (!colliding) {
      ++collisions;
      if (onEvent) onEvent(timeUs, "collision with " + what);
    }
    speed = 0;
  } else {
    speed = ds / dt;
    travelled += std::abs(ds);
  }
  colliding = hit;
  yawRate = dyaw / dt;
  accel = (speed - previousSpeed) / dt;
  pose = next;
  batteryVolts = std::max(0.0, batteryVolts - cfg.battery.drainPerMinute * dt / 60.0);
  if (cfg.latch.arm >= 0 && batteryVolts < cfg.latch.minVolts) latchQ = false;
  sensedTemp += (world.temperature(Vec2{pose.x, pose.y}) - sensedTemp) * std::min(1.0, dt / cfg.tempTau);
  timeUs += stepUs;
  if (onSample && timeUs >= nextSampleUs) {
    onSample(timeUs);
    nextSampleUs = timeUs + sampleEveryUs;
  }
}

void Vehicle::advanceTo(uint64_t t) {
  while (timeUs + stepUs <= t) step();
}

Vec2 Vehicle::sensorPosition(double x, double y) const {
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  return Vec2{pose.x + c * x - s * y, pose.y + s * x + c * y};
}

double Vehicle::lineSensorCoverage(size_t i) const {
  const auto& s = cfg.lineSensors.at(i);
  return world.lineCoverage(sensorPosition(s.x, s.y), s.spot);
}

double Vehicle::distanceReading(size_t i) const {
  const auto& d = cfg.distance.at(i);
  const Vec2 o = sensorPosition(d.x, d.y);
  double r = world.raycast(o, pose.yaw + d.yaw, d.maxRange);
  if (d.halfFov > 0)  // beam edges as well as the axis
    for (double a : {-d.halfFov, d.halfFov}) r = std::min(r, world.raycast(o, pose.yaw + d.yaw + a, d.maxRange));
  return r < d.minRange ? d.minRange : r;
}

double Vehicle::lineOffset() const {
  if (cfg.lineSensors.empty()) return world.lineCentreDistance(Vec2{pose.x, pose.y});
  double x = 0, y = 0;
  for (const auto& s : cfg.lineSensors) { x += s.x; y += s.y; }
  const double n = static_cast<double>(cfg.lineSensors.size());
  return world.lineCentreDistance(sensorPosition(x / n, y / n));
}

bool Vehicle::emittersOn() const {
  return cfg.irEnable < 0 || (board && board->outputLevel(cfg.irEnable) == 1);
}

bool Vehicle::analogInput(Board& b, int pin, double& volts) {
  std::uniform_real_distribution<double> noise(-0.02, 0.02);
  if (cfg.mux.out >= 0 && pin == cfg.mux.out) {
    const int channel = b.outputLevel(cfg.mux.s0) | (b.outputLevel(cfg.mux.s1) << 1) |
                        (b.outputLevel(cfg.mux.s2) << 2);
    return analogInput(b, kMuxPinBase + channel, volts);
  }
  for (const auto& f : cfg.fixedInputs)
    if (f.pin == pin) {
      volts = f.volts;
      return true;
    }
  if (cfg.latch.q >= 0 && pin == cfg.latch.q) {
    volts = latchQ ? 3.3 : 0.0;
    return true;
  }
  for (size_t i = 0; i < cfg.lineSensors.size(); ++i) {
    const auto& s = cfg.lineSensors[i];
    if (s.pin != pin) continue;
    if (!s.analog) {  // comparator output read on an analog pin: 0 V or 3.3 V
      int level = 0;
      digitalInput(b, pin, level);
      volts = level ? 3.3 : 0.0;
      return true;
    }
    if (s.darkVolts >= 0 && !emittersOn()) volts = s.darkVolts + noise(rng);
    else volts = s.offVolts + (s.onVolts - s.offVolts) * lineSensorCoverage(i) + noise(rng);
    return true;
  }
  for (size_t i = 0; i < cfg.distance.size(); ++i) {
    const auto& d = cfg.distance[i];
    if (d.kind != DistanceConfig::IRReflect || d.pin != pin) continue;
    double signal = 0.0;
    if (emittersOn()) {
      const double r = distanceReading(i) + d.noise * gauss(rng);
      if (std::isfinite(r))
        signal = std::max(0.0, std::min(1.0, (d.maxRange - r) / (d.maxRange - d.fullRange)));
    }
    volts = d.darkVolts - (d.darkVolts - d.nearVolts) * signal + noise(rng);
    return true;
  }
  for (size_t i = 0; i < cfg.distance.size(); ++i) {
    const auto& d = cfg.distance[i];
    if (d.kind != DistanceConfig::AnalogIR || d.pin != pin) continue;
    double r = distanceReading(i);
    if (!std::isfinite(r)) r = d.maxRange;
    r = std::max(d.minRange, std::min(d.maxRange, r + d.noise * gauss(rng)));
    volts = std::pow(27.728 / (r * 100.0), 1.0 / 1.2045);  // Sharp GP2Y0A21-like curve
    return true;
  }
  if (cfg.battery.pin == pin) {
    volts = batteryVolts / cfg.battery.divider;
    return true;
  }
  return false;
}

bool Vehicle::digitalInput(Board&, int pin, int& level) {
  for (size_t i = 0; i < cfg.lineSensors.size(); ++i) {
    const auto& s = cfg.lineSensors[i];
    if (s.pin != pin || s.analog) continue;
    const bool on = lineSensorCoverage(i) > 0.5;
    level = on ? s.onLevel : 1 - s.onLevel;
    return true;
  }
  for (size_t i = 0; i < cfg.distance.size(); ++i) {
    const auto& d = cfg.distance[i];
    if (d.kind != DistanceConfig::IRProximity || d.pin != pin) continue;
    const double r = distanceReading(i);
    const bool on = std::isfinite(r) && r + d.noise * gauss(rng) <= d.maxRange;
    level = on ? d.onLevel : 1 - d.onLevel;
    return true;
  }
  return false;
}

void Vehicle::outputChanged(Board& b, int pin) {
  if (cfg.latch.arm >= 0 && pin == cfg.latch.arm) {
    const int level = b.outputLevel(pin);
    if (level && !armLevel && batteryVolts >= cfg.latch.minVolts) latchQ = true;
    armLevel = level;
  }
  for (size_t i = 0; i < cfg.distance.size(); ++i) {
    if (cfg.distance[i].kind != DistanceConfig::Ultrasonic || cfg.distance[i].trig != pin) continue;
    const int level = b.outputLevel(pin);
    if (level && trigRise[i] == kNever) trigRise[i] = b.now();
    if (!level && trigRise[i] != kNever) {
      if (b.now() - trigRise[i] >= 8) trigFall[i] = b.now();  // >= ~10 us trigger pulse
      trigRise[i] = kNever;
    }
  }
}

bool Vehicle::pulseIn(Board& b, int pin, int state, uint64_t timeoutUs, uint64_t& durationUs) {
  for (size_t i = 0; i < cfg.distance.size(); ++i) {
    const auto& d = cfg.distance[i];
    if (d.kind != DistanceConfig::Ultrasonic || d.echo != pin) continue;
    const bool triggered = state == HIGH && trigFall[i] != kNever && b.now() - trigFall[i] < 5000;
    trigFall[i] = kNever;
    double r = triggered ? distanceReading(i) : std::numeric_limits<double>::infinity();
    const uint64_t burstUs = 450;  // transducer burst before the echo line rises
    if (!std::isfinite(r)) {
      b.spend(timeoutUs);
      durationUs = 0;
      return true;
    }
    r = std::max(d.minRange, r + d.noise * gauss(rng));
    const uint64_t echoUs = static_cast<uint64_t>(2.0 * r / 343.0 * 1e6);
    if (burstUs + echoUs > timeoutUs) {
      b.spend(timeoutUs);
      durationUs = 0;
      return true;
    }
    b.spend(burstUs + echoUs);
    durationUs = echoUs;
    return true;
  }
  return false;
}

bool Vehicle::temperature(Board&, double& celsius) {
  celsius = sensedTemp + cfg.tempOffset + cfg.tempNoise * gauss(rng);
  return true;
}

ImuSample Vehicle::imu(Board&) {
  ImuSample s;
  // Resolve the level-world acceleration, yaw and magnetic field in the
  // chassis axes of a board mounted parallel to the plate.
  const double c = std::cos(cfg.noseDown), p = std::sin(cfg.noseDown);
  const double forwardG = accel / 9.80665, yawDps = yawRate * 180.0 / kPi;
  s.ax = static_cast<float>(c * forwardG - p);
  s.ay = static_cast<float>(speed * yawRate / 9.80665);
  s.az = static_cast<float>(p * forwardG + c);
  s.gx = static_cast<float>(-p * yawDps + cfg.gyroNoiseDps * gauss(rng));
  s.gy = static_cast<float>(cfg.gyroNoiseDps * gauss(rng));
  s.gz = static_cast<float>(c * yawDps + cfg.gyroBiasDps + cfg.gyroNoiseDps * gauss(rng));
  // Horizontal field towards world +y, 20 uT; vertical component down, 40 uT.
  const double forwardField = 20.0 * std::sin(pose.yaw);
  s.mx = static_cast<float>(c * forwardField + p * 40.0);
  s.my = static_cast<float>(20.0 * std::cos(pose.yaw));
  s.mz = static_cast<float>(p * forwardField - c * 40.0);
  return s;
}

}  // namespace fwsim
