// =============================================================================
// qdrone2_tag_print.cpp
//
// Printable AprilTag 36h11 images for the room map and the calibration grid.
//
//   qdrone2_tag_print tags <first_id> <last_id> <size_m> <dpi> <out_dir>
//       one PNG per tag: black square of size_m at dpi, white border, id label
//   qdrone2_tag_print map <tag_map.yaml> <dpi> <out_dir>
//       every tag of a map with its own size
//   qdrone2_tag_print grid <rows> <cols> <tag_size_m> <spacing> <first_id> <dpi> <out.png>
//       AprilGrid calibration target (Kalibr-style, for an intrinsic calibration tool)
//
// Print at 100 % scale (no "fit to page") and measure the black square: use the
// measured size in the map / grid parameters.
// cv::imwrite stores no resolution in the PNG, so the printing program has to be told the dpi (or
// the physical size) explicitly. Output directories must already exist. Exit codes: 0 success,
// 1 file / map error, 2 usage error.
// =============================================================================
#include <cstdio>
#include <cstdlib>
#include <string>

#include <opencv2/imgcodecs.hpp>

#include "qdrone2_vision/qd2_vision.hpp"

// One printable sheet: tag `id` with a black square of `size` m at `dpi`, an extra white margin
// (a quarter of the square on each side, on top of the tag's own one-cell white border) and a
// caption strip below with the id and the nominal size.
static cv::Mat tag_sheet(apriltag_family_t* fam, int id, double size, double dpi) {
  const double ppm = dpi / 0.0254;  // pixels per metre
  // Square size rounded to a whole number of pixels per code cell (8 cells across the black square),
  // so the cells print sharply; the printed size can therefore differ slightly from `size`.
  //   sq = round(size * ppm / 8) * 8 px, printed edge = sq / ppm m, error <= 4 px / ppm
  //   e.g. 300 dpi: ppm = 11811 px/m, so at most 0.34 mm
  // The "size" of a tag everywhere in this package is this black square edge (the outer edge of
  // the black border), which is also what the detector's corners mark; the white border is not
  // included. A very small size * ppm (below 8 px) rounds to 0 and render_tag then falls back
  // to 1 px per cell.
  const int sq = static_cast<int>(std::round(size * ppm / fam->width_at_border)) * fam->width_at_border;
  // t is 10 cells wide: the 8-cell black square plus the one-cell white border on each side.
  cv::Mat t = qd2v::render_tag(fam, id, sq);
  // The extra white margin gives the detector a clean quiet zone around the tag even if the
  // sheet is mounted on a dark or busy surface, and leaves room to cut the paper.
  const int margin = sq / 4;
  cv::Mat img(t.rows + 2 * margin + 30, t.cols + 2 * margin, CV_8UC1, cv::Scalar(255));
  t.copyTo(img(cv::Rect(margin, margin, t.cols, t.rows)));
  // Caption in the 30 px strip below the margin (baseline 12 px above the bottom). It prints the
  // requested size, not the rounded sq / ppm; measure the print anyway. Font scale grows with
  // the square so the text stays readable at high dpi (its height extends up into the margin).
  char cap[96];
  snprintf(cap, sizeof(cap), "tag36h11 id %d  size %.3f m", id, size);
  cv::putText(img, cap, cv::Point(margin, img.rows - 12), cv::FONT_HERSHEY_SIMPLEX, std::max(0.4, sq / 900.0), cv::Scalar(0), 1,
              cv::LINE_AA);
  return img;
}

// Command-line dispatch on the mode word; numeric arguments are parsed with atoi / atof without
// validation (a non-number reads as 0).
int main(int argc, char** argv) {
  const std::string mode = argc > 1 ? argv[1] : "";
  // The detector is only created to own the tag36h11 family used for rendering.
  qd2v::TagDetector det;
  apriltag_family_t* fam = det.family();
  if (mode == "tags" && argc == 7) {
    const int a = atoi(argv[2]), b = atoi(argv[3]);
    const double size = atof(argv[4]), dpi = atof(argv[5]);
    for (int id = a; id <= b; ++id) {
      const std::string f = std::string(argv[6]) + "/tag36h11_" + std::to_string(id) + ".png";
      if (!cv::imwrite(f, tag_sheet(fam, id, size, dpi))) { fprintf(stderr, "cannot write %s\n", f.c_str()); return 1; }
    }
    printf("wrote %d tags to %s\n", b - a + 1, argv[6]);
    return 0;
  }
  // map mode: same sheets, but ids and sizes come from a tag map YAML (e.g. a planned layout or
  // the output of qdrone2_tag_mapping), so every tag is printed at the size the map expects.
  if (mode == "map" && argc == 5) {
    qd2v::TagMap m;
    std::string err;
    if (!m.load_yaml(argv[2], &err)) { fprintf(stderr, "%s\n", err.c_str()); return 1; }
    for (const auto& kv : m.tags) {
      const std::string f = std::string(argv[4]) + "/tag36h11_" + std::to_string(kv.first) + ".png";
      if (!cv::imwrite(f, tag_sheet(fam, kv.first, kv.second.size, atof(argv[3])))) {
        fprintf(stderr, "cannot write %s\n", f.c_str());
        return 1;
      }
    }
    printf("wrote %zu tags to %s\n", m.tags.size(), argv[4]);
    return 0;
  }
  // grid mode: an AprilGrid of rows x cols tags, ids first_id .. first_id + rows * cols - 1 in
  // row-major order; the gap between neighbouring black squares is spacing * tag_size (Kalibr's
  // tagSpacing convention). The whole board is one PNG.
  if (mode == "grid" && argc == 9) {
    qd2v::AprilGrid g;
    g.rows = atoi(argv[2]);
    g.cols = atoi(argv[3]);
    g.tag_size = atof(argv[4]);
    g.spacing = atof(argv[5]);
    g.first_id = atoi(argv[6]);
    // Below 0.25 the one-cell white borders (1/8 of the tag on each side) of neighbouring tags overlap.
    if (g.spacing < 0.25) { fprintf(stderr, "spacing must be >= 0.25\n"); return 2; }  // usage error
    if (!cv::imwrite(argv[8], g.render(fam, atof(argv[7])))) { fprintf(stderr, "cannot write %s\n", argv[8]); return 1; }
    printf("wrote %s\n", argv[8]);
    return 0;
  }
  fprintf(stderr,
          "usage:\n  %s tags <first_id> <last_id> <size_m> <dpi> <out_dir>\n  %s map <tag_map.yaml> <dpi> <out_dir>\n"
          "  %s grid <rows> <cols> <tag_size_m> <spacing> <first_id> <dpi> <out.png>\n",
          argv[0], argv[0], argv[0]);
  return 2;
}
