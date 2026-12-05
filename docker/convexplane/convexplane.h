// Reconstruction of the "shapes/convexplane.h" header that LiPMatch includes
// from the authors' private, modified copy of slam6d/3DTK
// (/home/jjwen/software/slam6d-code). Upstream 3DTK's ConvexPlane has no
// constructor taking a PCL cloud and no rPlanes() method, so the two members
// LiPMatch uses (include/LiPMatch/Plane.h, Plane::calcConvexHull) are
// re-implemented here on top of 3DTK's Jarvis-march convex hull
// (src/shapes/convexplane.cc, GPL-3, Borrmann/Dumitru/Nuechter).
//
//   ConvexPlane(double plane[4], pcl::PointCloud<pcl::PointXYZI>::Ptr cloud)
//       plane = (n_x, n_y, n_z, rho) with n.x = rho
//   std::vector<std::vector<double>> rPlanes()
//       3-D vertices of the convex hull of the cloud projected on the plane
#ifndef __CONVEX_PLANE_H__
#define __CONVEX_PLANE_H__

#include <list>
#include <vector>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

class ConvexPlane {
public:
  static bool furtherleft(double *start, double *point, double *end);
  static void JarvisMarchConvexHull(std::list<double *> &points,
                                    std::vector<double *> &convex_hull);

  ConvexPlane(double plane[4], pcl::PointCloud<pcl::PointXYZI>::Ptr points);
  ~ConvexPlane();
  ConvexPlane(const ConvexPlane &) = delete;
  ConvexPlane &operator=(const ConvexPlane &) = delete;

  std::vector<std::vector<double>> rPlanes();

  double n[3];
  double rho;
  char direction;
  std::vector<double *> convex_hull;

private:
  std::vector<double *> all_points_;  // owns every projected 2-D point
};

#endif
