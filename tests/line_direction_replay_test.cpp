// Replays the 2026-12-03 RevD left-outer bench CSVs through the firmware's own
// Line::strength() (firmware/revd/CarMain/line.cpp) and checks the line direction.
//
// Built twice by scripts/test-host.sh:
//   -DLINE_IS_DARK=0  the setting the bench needs: black tape must give a higher
//                     line strength than the wood before and after it.
//   -DLINE_IS_DARK=1  the old RevD default: expected to come out reversed.
//
// Only the CSV column "左外" (line[0]) is used. Row numbers count data rows from 1,
// header excluded, and select the stable part of each segment (see the README in
// tests/data/line-bench-20261203).
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include "../firmware/revd/CarMain/line.h"

namespace {

struct Segment {
  const char* name;
  int first, last;       // 1-based data rows, inclusive
  double expectedMean;   // from the bench write-up, 0.1 resolution
};

struct Recording {
  const char* file;
  Segment seg[3];        // wood before, tape, wood after
  int partition[2];      // optional: every row split at these first rows of tape / wood-after
  double partitionDiff[2];
};

const Recording kRecordings[] = {
  {"2026-12-03T02-43-26-173Z_标定_b993b8bb.csv",
   {{"wood-before", 1, 19, 3278.8}, {"tape", 24, 39, 3635.1}, {"wood-after", 41, 53, 3319.8}},
   {0, 0}, {0, 0}},
  {"2026-12-03T02-45-02-164Z_标定_b5e1a1e2.csv",
   {{"wood-before", 1, 20, 3346.4}, {"tape", 24, 40, 3637.4}, {"wood-after", 42, 52, 3332.9}},
   // All 52 rows, transitions included: 1-20 wood, 21-40 tape, 41-52 wood.
   {21, 41}, {271.4, 256.3}},
};

const double kMinDiff = 200.0;  // pass criterion, ADC counts, tape vs each wood segment

int failures = 0;

void check(bool ok, const char* what) {
  if (!ok) {
    printf("FAIL: %s\n", what);
    failures++;
  }
}

std::vector<std::string> splitCsv(const std::string& line) {
  std::vector<std::string> out;
  std::string cur;
  bool quoted = false;
  for (char c : line) {
    if (c == '"') quoted = !quoted;
    else if (c == ',' && !quoted) { out.push_back(cur); cur.clear(); }
    else if (c != '\r' && c != '\n') cur += c;
  }
  out.push_back(cur);
  return out;
}

std::string trim(std::string s) {
  if (s.compare(0, 3, "\xEF\xBB\xBF") == 0) s.erase(0, 3);  // UTF-8 BOM
  while (!s.empty() && (s.back() == ' ' || s.back() == '\t')) s.pop_back();
  while (!s.empty() && (s[0] == ' ' || s[0] == '\t')) s.erase(0, 1);
  return s;
}

// Returns the 左外 column of every data row.
std::vector<double> loadLeftOuter(const std::string& path) {
  std::vector<double> v;
  FILE* f = fopen(path.c_str(), "rb");
  if (!f) { printf("FAIL: cannot open %s\n", path.c_str()); failures++; return v; }
  char buf[4096];
  int col = -1;
  while (fgets(buf, sizeof buf, f)) {
    std::vector<std::string> cells = splitCsv(buf);
    if (col < 0) {
      for (size_t i = 0; i < cells.size(); i++)
        if (trim(cells[i]) == "左外") col = int(i);
      if (col < 0) { printf("FAIL: no 左外 column in %s\n", path.c_str()); failures++; break; }
      continue;
    }
    if (trim(cells[0]).empty() && cells.size() == 1) continue;  // blank line
    if (int(cells.size()) <= col) { printf("FAIL: short row in %s\n", path.c_str()); failures++; break; }
    v.push_back(atof(trim(cells[col]).c_str()));
  }
  fclose(f);
  return v;
}

double mean(const std::vector<double>& x, int first, int last) {
  double s = 0;
  for (int r = first; r <= last; r++) s += x[r - 1];
  return s / (last - first + 1);
}

// Mean Line::strength() of channel 0 over a segment, and the share of samples at or
// above LINE_FOUND_THRESH (the per-channel "sees the line" level in Line::position).
void strengthStats(const std::vector<double>& x, int first, int last, double& m, double& found) {
  double s = 0; int n = 0, hit = 0;
  for (int r = first; r <= last; r++, n++) {
    float d = Line::strength(0, uint16_t(lround(x[r - 1])));
    s += d;
    if (d >= LINE_FOUND_THRESH) hit++;
  }
  m = s / n;
  found = double(hit) / n;
}

// Puts the firmware calibration in the state a 'k' sweep over this recording would
// leave on channel 0. Channels 1-3 were not wired on the bench; they get a dummy
// 0 / ADC_MAX pair only so that Line::isCalibrated() turns true.
void calibrateFrom(const std::vector<double>& x) {
  Line::resetCalibration();
  for (size_t r = 0; r < x.size(); r++) {
    uint16_t s[NUM_LINE];
    s[0] = uint16_t(lround(x[r]));
    for (int i = 1; i < NUM_LINE; i++) s[i] = (r & 1) ? ADC_MAX : 0;
    Line::addCalibrationSample(s);
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) { fprintf(stderr, "usage: %s <csv dir>\n", argv[0]); return 2; }
  const std::string dir = argv[1];
  printf("LINE_IS_DARK=%d (line strength rises with %s line value)\n",
         LINE_IS_DARK, LINE_IS_DARK ? "LOWER" : "HIGHER");

  for (const Recording& rec : kRecordings) {
    std::vector<double> x = loadLeftOuter(dir + "/" + rec.file);
    if (x.empty()) continue;
    printf("\n%s  (%zu rows)\n", rec.file, x.size());
    double raw[3];
    for (int k = 0; k < 3; k++) {
      const Segment& sg = rec.seg[k];
      check(sg.last <= int(x.size()), "segment inside recording");
      if (sg.last > int(x.size())) return 1;
      raw[k] = mean(x, sg.first, sg.last);
      char msg[128];
      snprintf(msg, sizeof msg, "%s mean %.2f matches write-up %.1f", sg.name, raw[k], sg.expectedMean);
      check(fabs(raw[k] - sg.expectedMean) <= 0.05 + 1e-9, msg);
    }
    printf("  raw line[0] mean   wood %.1f | tape %.1f | wood %.1f   tape-wood %+.1f / %+.1f\n",
           raw[0], raw[1], raw[2], raw[1] - raw[0], raw[1] - raw[2]);
    check(raw[1] - raw[0] >= kMinDiff && raw[1] - raw[2] >= kMinDiff, "raw tape - wood >= 200 counts");
    if (rec.partition[0]) {
      const int n = int(x.size()), t0 = rec.partition[0], w1 = rec.partition[1];
      double pw0 = mean(x, 1, t0 - 1), pt = mean(x, t0, w1 - 1), pw1 = mean(x, w1, n);
      printf("  all rows 1-%d | %d-%d | %d-%d   tape-wood %+.2f / %+.2f\n",
             t0 - 1, t0, w1 - 1, w1, n, pt - pw0, pt - pw1);
      check(fabs(pt - pw0 - rec.partitionDiff[0]) <= 0.06 && fabs(pt - pw1 - rec.partitionDiff[1]) <= 0.06,
            "transition-inclusive differences match write-up");
      check(pt - pw0 >= kMinDiff && pt - pw1 >= kMinDiff, "transition-inclusive tape - wood >= 200 counts");
    }

    for (int mode = 0; mode < 2; mode++) {
      if (mode == 0) Line::resetCalibration(); else calibrateFrom(x);
      double m[3], fr[3];
      for (int k = 0; k < 3; k++) strengthStats(x, rec.seg[k].first, rec.seg[k].last, m[k], fr[k]);
      printf("  strength %-12s wood %.3f | tape %.3f | wood %.3f   (>= %.2f: %3.0f%% | %3.0f%% | %3.0f%%)\n",
             mode ? "k-calibrated" : "uncalibrated", m[0], m[1], m[2], LINE_FOUND_THRESH,
             100 * fr[0], 100 * fr[1], 100 * fr[2]);
      bool tapeHigher = m[1] > m[0] && m[1] > m[2];
      bool tapeLower = m[1] < m[0] && m[1] < m[2];
      check(LINE_IS_DARK ? tapeLower : tapeHigher,
            LINE_IS_DARK ? "old default reads tape as weaker than wood"
                         : "tape gives a higher line strength than both wood segments");
    }
  }

  if (failures) { printf("\n%d check(s) failed\n", failures); return 1; }
  printf("\nReplay checks passed for LINE_IS_DARK=%d.\n", LINE_IS_DARK);
  return 0;
}
