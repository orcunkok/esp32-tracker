#pragma once
// Kept in a header so Arduino's auto-generated prototypes can see these types.
struct Ball {
  bool found;
  int x, y, w, h, pixels;  // center, box size (px), blob cells
  float diam_px;           // diameter refined at full resolution
  float dist_mm;           // smoothed distance estimate
  float cx, cy;            // blob centre of mass (px), sub-pixel: steadier than the box centre
};
// Byte offsets inside a 4-byte YUV422 macropixel (2 pixels share U and V).
struct YuvLayout { int y0, u, y1, v; };
