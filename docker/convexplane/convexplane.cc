// See convexplane.h: reconstruction of the authors' modified 3DTK ConvexPlane.
#include "shapes/convexplane.h"
#include <cmath>
#include <stdexcept>

bool ConvexPlane::furtherleft(double *start, double *point, double *end) {
  double tmp = (end[0] - start[0]) * (point[1] - start[1]) -
               (point[0] - start[0]) * (end[1] - start[1]);
  if (std::fabs(tmp) < 0.0000000001) {
    double l1 = (point[0] - start[0]) * (point[0] - start[0]) +
                (point[1] - start[1]) * (point[1] - start[1]);
    double l2 = (end[0] - start[0]) * (end[0] - start[0]) +
                (end[1] - start[1]) * (end[1] - start[1]);
    return (l1 > l2);
  }
  return tmp > 0;
}

// Jarvis march, as in 3DTK src/shapes/convexplane.cc
void ConvexPlane::JarvisMarchConvexHull(std::list<double *> &points,
                                        std::vector<double *> &convex_hull) {
  std::list<double *>::iterator itr = points.begin();
  std::list<double *>::iterator end = itr;
  while (itr != points.end()) {
    if ((*end)[0] > (*itr)[0]) end = itr;
    itr++;
  }
  double *anchor = (*end);
  convex_hull.push_back(anchor);
  double *start = convex_hull[0];
  double *current = (*points.begin());
  bool closed = true;
  size_t guard = 0, maxIter = points.size() + 2;
  do {
    closed = true;
    itr = points.begin();
    end = points.begin();
    while (itr != points.end()) {
      if (furtherleft(start, (*itr), current)) {
        end = itr;
        current = (*end);
        closed = false;
      }
      itr++;
    }
    start = current;
    if (!closed) {
      convex_hull.push_back(current);
      end = points.erase(end);
    }
    current = anchor;
  } while (start != anchor && ++guard < maxIter);
}

ConvexPlane::ConvexPlane(double plane[4],
                         pcl::PointCloud<pcl::PointXYZI>::Ptr points) {
  for (int i = 0; i < 3; i++) n[i] = plane[i];
  rho = plane[3];
  double norm = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
  if (norm > 0) for (int i = 0; i < 3; i++) n[i] /= norm;

  if (std::fabs(n[0]) < std::fabs(n[1])) {
    direction = (std::fabs(n[1]) < std::fabs(n[2])) ? 'z' : 'y';
  } else if (std::fabs(n[2]) < std::fabs(n[0])) {
    direction = 'x';
  } else {
    direction = 'z';
  }

  std::list<double *> point_list;
  for (const auto &p : points->points) {
    double *pt = new double[2];
    switch (direction) {
      case 'x': pt[0] = p.y; pt[1] = p.z; break;
      case 'y': pt[0] = p.x; pt[1] = p.z; break;
      default:  pt[0] = p.x; pt[1] = p.y; break;
    }
    all_points_.push_back(pt);
    point_list.push_back(pt);
  }
  if (!point_list.empty()) JarvisMarchConvexHull(point_list, convex_hull);
}

ConvexPlane::~ConvexPlane() {
  for (double *p : all_points_) delete[] p;
}

std::vector<std::vector<double>> ConvexPlane::rPlanes() {
  std::vector<std::vector<double>> hull;
  for (double *it : convex_hull) {
    std::vector<double> point(3);
    switch (direction) {
      case 'x':
        point[0] = (rho - it[0] * n[1] - it[1] * n[2]) / n[0];
        point[1] = it[0];
        point[2] = it[1];
        break;
      case 'y':
        point[0] = it[0];
        point[1] = (rho - it[0] * n[0] - it[1] * n[2]) / n[1];
        point[2] = it[1];
        break;
      default:
        point[0] = it[0];
        point[1] = it[1];
        point[2] = (rho - it[0] * n[0] - it[1] * n[1]) / n[2];
        break;
    }
    hull.push_back(point);
  }
  return hull;
}
