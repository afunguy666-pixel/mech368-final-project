#pragma once
#include "config.h"
#include <math.h>

// Rev3, 50 mm tape. Positive angles turn left. Distance is signed axle
// travel in mm, yaw is continuous in degrees. No map or cone coordinates.
class Navigation {
 public:
  enum Phase { Follow, Advance, Pivot, Out, Pass, Seek, Align, Halt, Scan };
  enum Result { Running, End, Blocked };
  static constexpr float cruise = AUTO_BASE_SPEED * 8.0f;
  static constexpr float approach = 3.4f;  // wheel rad/s
  static constexpr float offset = 205.0f;
  static constexpr float bypass = 475.0f;
  static constexpr float seekLimit = 340.0f;

  void start(uint32_t now) {
    *this = Navigation();
    enter(Follow, now);
  }

  Result update(uint32_t now, float ds, float yaw, float rate, uint8_t tape,
                float pos, int obsL, int obsR, float& left, float& right) {
    left = right = 0;
    distance += ds;
    const float d = distance - origin;
    const bool obstacle = obsL || obsR;
    // The longest uninterrupted leg on the modeled course is 1.17 m.
    // Bound travel if a failed array reports constant tape or a wheel slips.
    if (phase == Follow && (d > 1600 || now - since > 25000)) return Blocked;
    if (phase != Follow && (now - since > 9500 || d < -15)) return Blocked;
    if (detouring && now - detourStart > 30000) return Blocked;
    switch (phase) {
      case Follow: {
        if (obstacle) {
          // Both may fire on an offset cone. Prefer the weaker side.
          side = obsL >= obsR ? -1 : 1;
          detouring = true;
          detourStart = now;
          pathYaw = reference;
          Serial.println("[NAV] detour");
          turn(pathYaw + side * 90, Out, now);
          break;
        }
        // Three probes can also mean lateral error. Remember the branch
        // only briefly, and require the far tape edge before advancing.
        const int edge = tape == 7 ? 1 : tape == 14 ? -1 : 0;
        if (edge != previousEdge) wide = 0;
        previousEdge = edge;
        if (tape == 6) lastCentred = distance;
        if (d > 85 && edge && ++wide == 2 && distance - lastCentred < 16) {
          branch = edge;
          lastWide = distance;
        }
        if (distance - lastWide > 70) branch = 0;
        if (!tape) {
          if (++missing < 4) break;
          if (!branch) return End;
          side = branch;
          Serial.println("[NAV] corner");
          // Scan the exit while the axle is still a full look-ahead away.
          // Turning on the corner itself sweeps the long nose into a cone
          // before either forward-facing beam can see it.
          targetDistance = BAR_AHEAD_MM - 25 - 48;
          approachYaw = reference;
          turn(reference + side * 65, Scan, now);
          break;
        }
        missing = 0;
        if (branch) {
          straight(approach, reference - yaw, rate, left, right);
          break;
        }
        // Damping from the gyro avoids differentiating a stepped centroid.
        // A transverse tape edge must not pull us into an early turn.
        const float correction = bound(-pos * 42, 22);
        const float goal = reference + correction;
        straight(cruise - 1.4f * fabsf(pos), goal - yaw, rate, left, right);
        reference += 0.012f * (yaw - reference);
        break;
      }
      case Advance:
        if (obstacle) return Blocked;
        if (d >= targetDistance) {
          // Cut the corner slightly. Aim the forward bar back across the
          // outgoing tape, then resume steering relative to the 90° leg.
          turn(reference + side * (detouring ? 90 : 76), Align, now);
        } else straight(approach, reference - yaw, rate, left, right);
        break;
      case Pivot: {
        // Allow coast after a straight leg. Approach slowly and release
        // before the target to absorb the last few degrees of rotation.
        if (now - since < 160) break;
        const float err = targetYaw - yaw;
        if (next == Scan && obstacle) {
          detouring = true;
          detourStart = now;
          // Unwind away from the cone, then run parallel to the exit.
          pathYaw = approachYaw - side * 270;
          Serial.println("[NAV] detour");
          turn(pathYaw + side * 90, Out, now);
          break;
        }
        if (!detouring && next == Align && obstacle) return Blocked;
        if (fabsf(err) < 2.0f || (err * rate > 0 && fabsf(err) < 0.045f * fabsf(rate))) {
          reference = targetYaw;
          enter(next, now);
          break;
        }
        const float spin = copysignf(fminf(3.4f, fmaxf(1.6f, 0.11f * fabsf(err))), err);
        wheels(0, spin, left, right);
        break;
      }
      case Scan:
        turn(approachYaw, Advance, now);
        break;
      case Out:
        if (obstacle) return Blocked;
        if (d >= offset) turn(pathYaw, Pass, now);
        else straight(approach, reference - yaw, rate, left, right);
        break;
      case Pass:
      case Seek:
        if (obstacle) return Blocked;
        // A short connector may lead straight onto the next perpendicular
        // leg while passing. In either case put the axle over the tape first.
        if (tape && (phase == Seek || d > 190)) ++found;
        else found = 0;
        if (found >= 3) {
          targetDistance = BAR_AHEAD_MM + 25 - 6;
          enter(Advance, now);
        } else if (phase == Pass && d >= bypass) {
          turn(pathYaw - side * 90, Seek, now);
        } else if (phase == Seek && d >= seekLimit) return Blocked;
        else straight(approach, reference - yaw, rate, left, right);
        break;
      case Align:
        if (now - since < 180) break;
        if (!tape) return Blocked;
        if (detouring && fabsf(pos) > 0.26f) {
          // Finish the rejoin on the measured stripe, correcting yaw drift
          // accumulated during the open stretch away from the tape.
          wheels(0, pos > 0 ? -1.5f : 1.5f, left, right);
          break;
        }
        if (detouring) reference = yaw;
        if (!detouring) reference = approachYaw + side * 90;
        if (detouring) Serial.println("[NAV] rejoined");
        detouring = false;
        branch = wide = missing = previousEdge = 0;
        enter(Follow, now);
        break;
      default: return Blocked;
    }
    return Running;
  }

 private:
  Phase phase = Halt, next = Halt;
  uint32_t since = 0, detourStart = 0;
  float distance = 0, origin = 0, reference = 0, pathYaw = 0, targetYaw = 0;
  float targetDistance = 0, lastWide = 0, approachYaw = 0, lastCentred = -100;
  int side = 0, branch = 0, previousEdge = 0, wide = 0, missing = 0, found = 0;
  bool detouring = false;
  static float bound(float x, float limit) { return fmaxf(-limit, fminf(x, limit)); }
  static void wheels(float v, float w, float& left, float& right) {
    left = bound(v - w, 7.0f) / 8.0f;
    right = bound(v + w, 7.0f) / 8.0f;
  }
  static void straight(float v, float err, float rate, float& l, float& r) {
    const float trim = (TRACK_MM / WHEEL_DIAMETER_MM) * 0.017453293f * (5.0f * err - 0.30f * rate);
    wheels(v, bound(trim, v - 0.6f), l, r);
  }
  void enter(Phase p, uint32_t now) {
    phase = p;
    since = now;
    origin = distance;
    found = 0;
    const char* names[] = {"follow","advance","pivot","out","pass","seek","align","halt","scan"};
    Serial.print("[phase] "); Serial.println(names[p]);
  }
  void turn(float angle, Phase after, uint32_t now) {
    targetYaw = angle;
    next = after;
    enter(Pivot, now);
  }
};
