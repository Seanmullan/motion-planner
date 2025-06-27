// TEST(VizTest, Viz) {
//   std::vector<std::vector<Point>> layers = {
//       {Point(-1, -1)},
//       {Point(1, 1)},
//       {Point(-2, 10), Point(-1, 10), Point(0, 10), Point(1, 10), Point(2, 10)},
//       {Point(-2, 20), Point(-1, 20), Point(0, 20), Point(1, 20), Point(2, 20)},
//       {Point(-2, 30), Point(-1, 30), Point(0, 30), Point(1, 30), Point(2, 30)},
//   };
//   const auto splines = ComputeSplineLattice(layers);

//   std::ofstream file("splines.csv");
//   for (const auto& spline : splines) {
//     for (double s = 0; s <= spline.max_parameter(); s += 0.1) {
//       auto p = spline(s);
//       file << p.x << "," << p.y << "\n";
//     }
//     file << "\n";
//   }
// }