// geom_core.cpp — lõi C++ của robot7dof_bridge/geom.py (rà soát 17/12: chuyển Python -> C++).
//
// Python (geom.py) vẫn giữ: đọc URDF, Planning Scene, ACM, danh sách cặp (ia, ib) — làm MỘT lần mỗi phiên bản cảnh.
// C++ làm phần chạy mỗi truy vấn: đặt mọi hình theo tư thế các khâu, lọc cặp bằng mặt cầu bao, bao lồi (GJK), rồi
// khoảng cách / va chạm chính xác bằng coal. Quy tắc giống hệt bản Python (kiểm chéo: test/test_geom_cpp.py,
// test/geom_xcheck.py). Mọi hàm tính nhả GIL -> luồng Python khác (lập trước, executor ROS) chạy song song được.
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <coal/BVH/BVH_model.h>
#include <coal/collision.h>
#include <coal/distance.h>
#include <coal/mesh_loader/loader.h>
#include <coal/shape/convex.h>
#include <coal/shape/geometric_shapes.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace py = pybind11;
using GeomPtr = std::shared_ptr<coal::CollisionGeometry>;
using Mat4 = Eigen::Matrix4d;
using Vec3 = Eigen::Vector3d;

namespace {

constexpr double BIG = 1e9;

struct Geom {
  GeomPtr shape, hull;
  bool exact_is_hull = false;  // hình chính xác chính là bao lồi (mesh đã lồi, hoặc hình cơ bản)
  Vec3 c = Vec3::Zero();       // tâm cầu bao trong hệ của hình
  double r = 0.0;
};

struct Body {
  int geom = -1;
  Mat4 T = Mat4::Identity();  // tư thế hình: trong hệ khâu mang (link >= 0) hoặc trong world (link = -1)
  int link = -1;
};

using IdxArr = py::array_t<int64_t, py::array::c_style | py::array::forcecast>;
using DblArr = py::array_t<double, py::array::c_style | py::array::forcecast>;

class Kernel {
 public:
  Kernel() {
    dreq_.enable_signed_distance = true;
    creq_.security_margin = -1e-6;  // hai mặt chỉ chạm nhau không tính là va chạm (như geom.py / FCL)
  }

  // ---------------- hình học (thêm một lần, dùng lại theo chỉ số)
  int add_primitive(const std::string& kind, const std::vector<double>& d) {
    GeomPtr s;
    if (kind == "box" && d.size() >= 3) s = std::make_shared<coal::Box>(d[0], d[1], d[2]);
    else if (kind == "sphere" && d.size() >= 1) s = std::make_shared<coal::Sphere>(d[0]);
    else if (kind == "cylinder" && d.size() >= 2) s = std::make_shared<coal::Cylinder>(d[0], d[1]);  // (bán kính, dài)
    else if (kind == "cone" && d.size() >= 2) s = std::make_shared<coal::Cone>(d[0], d[1]);
    else throw std::invalid_argument("hình không hỗ trợ: " + kind);
    return push(s, s);
  }

  int add_mesh_file(const std::string& path, const std::vector<double>& scale) {
    if (scale.size() != 3) throw std::invalid_argument("scale phải có 3 số");
    auto key = std::make_tuple(path, scale[0], scale[1], scale[2]);
    auto it = mesh_cache_.find(key);
    if (it != mesh_cache_.end()) return it->second;
    coal::MeshLoader loader;
    coal::BVHModelPtr_t m = loader.load(path, Vec3(scale[0], scale[1], scale[2]));
    int id = push_mesh(m);
    mesh_cache_[key] = id;
    return id;
  }

  int add_mesh(const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>& V,
               const Eigen::Matrix<int64_t, Eigen::Dynamic, 3, Eigen::RowMajor>& F) {
    auto m = std::make_shared<coal::BVHModel<coal::OBBRSS>>();
    m->beginModel(static_cast<unsigned>(F.rows()), static_cast<unsigned>(V.rows()));
    coal::MatrixX3s pts = V;
    coal::Matrixx3i tri = F.cast<coal::Matrixx3i::Scalar>();
    m->addVertices(pts);
    m->addTriangles(tri);
    m->endModel();
    return push_mesh(m);
  }

  std::tuple<Vec3, double, bool> geom_info(int g) const {
    const Geom& G = geoms_.at(static_cast<size_t>(g));
    return {G.c, G.r, G.exact_is_hull};
  }

  // ---------------- cảnh: thứ tự thân y như SceneGeom.place (khâu robot + vật cầm, rồi vật cản)
  void set_bodies(const std::vector<int>& geom, const std::vector<Mat4>& T, const std::vector<int>& link) {
    if (geom.size() != T.size() || geom.size() != link.size()) throw std::invalid_argument("độ dài không khớp");
    std::vector<Body> b(geom.size());
    for (size_t i = 0; i < geom.size(); ++i) {
      if (geom[i] < 0 || static_cast<size_t>(geom[i]) >= geoms_.size()) throw std::out_of_range("chỉ số hình sai");
      b[i] = Body{geom[i], T[i], link[i]};
    }
    bodies_.swap(b);
  }

  size_t n_bodies() const { return bodies_.size(); }

  // ---------------- truy vấn. L: (số khâu, 4, 4) tư thế các khâu trong world, theo thứ tự Python giữ
  py::tuple distances(const DblArr& L, const IdxArr& ia, const IdxArr& ib, double thr) {
    Placed P = place(L);
    auto a = ia.unchecked<1>();
    auto b = ib.unchecked<1>();
    const py::ssize_t n = check_pairs(ia, ib);
    std::vector<int64_t> idx;
    std::vector<double> d;
    std::vector<Vec3> p, po, nv;
    {
      py::gil_scoped_release nogil;
      if (!(thr > 0)) thr = BIG;
      for (py::ssize_t k = 0; k < n; ++k) {
        const int i = static_cast<int>(a(k)), j = static_cast<int>(b(k));
        if (lower_bound(P, i, j) >= thr) continue;
        if (!both_exact(i, j) && dist(P, i, j, true) >= thr) continue;
        coal::DistanceResult rs;
        const double dd = dist(P, i, j, false, &rs);
        if (dd >= thr) continue;
        Vec3 p1 = rs.nearest_points[0], p2 = rs.nearest_points[1];
        Vec3 v = p1 - p2;
        const double nvn = v.norm();
        Vec3 nn;
        if (dd > 1e-5 && nvn > 1e-9) {
          nn = v / nvn;
        } else {  // chạm / lún: pháp tuyến coal (từ a sang b) đổi chiều
          nn = -Vec3(rs.normal);
          const double m = nn.norm();
          if (m > 0) nn /= m;
        }
        idx.push_back(k);
        d.push_back(dd);
        p.push_back(p1);
        po.push_back(p2);
        nv.push_back(nn);
      }
    }
    return py::make_tuple(to_arr(idx), to_arr(d), to_arr3(p), to_arr3(po), to_arr3(nv));
  }

  bool clear_of(const DblArr& L, const IdxArr& ia, const IdxArr& ib, const DblArr& thr) {
    Placed P = place(L);
    const py::ssize_t n = check_pairs(ia, ib);
    if (thr.size() != n) throw std::invalid_argument("thr phải cùng độ dài với cặp");
    auto a = ia.unchecked<1>();
    auto b = ib.unchecked<1>();
    auto t = thr.unchecked<1>();
    py::gil_scoped_release nogil;
    for (py::ssize_t k = 0; k < n; ++k) {
      const int i = static_cast<int>(a(k)), j = static_cast<int>(b(k));
      if (lower_bound(P, i, j) >= t(k)) continue;
      if (!both_exact(i, j) && dist(P, i, j, true) >= t(k)) continue;
      if (dist(P, i, j, false) < t(k)) return false;
    }
    return true;
  }

  // khoảng cách từ các thân idx tới một hộp (vật cản động: half = nửa cạnh đã nới, Tb = tư thế hộp trong world)
  py::tuple box_distances(const DblArr& L, const IdxArr& idx, const Vec3& half, const Mat4& Tb, double thr) {
    Placed P = place(L);
    if (idx.ndim() != 1) throw std::invalid_argument("idx phải là mảng 1 chiều");
    auto ix = idx.unchecked<1>();
    for (py::ssize_t k = 0; k < idx.size(); ++k)
      if (ix(k) < 0 || static_cast<size_t>(ix(k)) >= bodies_.size()) throw std::out_of_range("chỉ số thân sai");
    std::vector<int64_t> out_i;
    std::vector<double> d;
    std::vector<Vec3> p, po, nv;
    {
      py::gil_scoped_release nogil;
      coal::Box box(2.0 * half[0], 2.0 * half[1], 2.0 * half[2]);
      box.computeLocalAABB();
      const Eigen::Matrix3d R = Tb.block<3, 3>(0, 0);
      const Vec3 c = Tb.block<3, 1>(0, 3);
      const coal::Transform3s tfo(R, c);
      const double r_ob = half.norm();
      for (py::ssize_t k = 0; k < idx.size(); ++k) {
        const int i = static_cast<int>(ix(k));
        const Geom& G = geoms_[bodies_[i].geom];
        if ((P.C[i] - c).norm() - G.r - r_ob >= thr) continue;
        coal::DistanceResult rs;
        const double dd = coal::distance(G.shape.get(), P.tf[i], &box, tfo, dreq_, rs);
        if (dd >= thr) continue;
        Vec3 p1 = rs.nearest_points[0], p2 = rs.nearest_points[1];
        Vec3 v = p1 - p2;
        const double nvn = v.norm();
        Vec3 nn;
        if (dd > 1e-5 && nvn > 1e-9) {
          nn = v / nvn;
        } else {
          nn = -Vec3(rs.normal);
          const double m = nn.norm();
          if (m > 0) nn /= m;
        }
        out_i.push_back(i);
        d.push_back(dd);
        p.push_back(p1);
        po.push_back(p2);
        nv.push_back(nn);
      }
    }
    return py::make_tuple(to_arr(out_i), to_arr(d), to_arr3(p), to_arr3(po), to_arr3(nv));
  }

  // bỏ các hình thêm sau n (hình của cảnh cũ: vật cản camera đổi kích thước liên tục -> không giữ mãi trong bộ nhớ)
  void truncate_geoms(size_t n) {
    if (n >= geoms_.size()) return;
    for (const Body& b : bodies_)
      if (static_cast<size_t>(b.geom) >= n) { bodies_.clear(); break; }
    geoms_.resize(n);
    for (auto it = mesh_cache_.begin(); it != mesh_cache_.end();)
      it = (static_cast<size_t>(it->second) >= n) ? mesh_cache_.erase(it) : std::next(it);
  }

  size_t n_geoms() const { return geoms_.size(); }

  // chỉ số cặp va chạm đầu tiên (theo thứ tự ia, ib), -1 nếu không có
  int64_t first_collision(const DblArr& L, const IdxArr& ia, const IdxArr& ib) {
    Placed P = place(L);
    const py::ssize_t n = check_pairs(ia, ib);
    auto a = ia.unchecked<1>();
    auto b = ib.unchecked<1>();
    py::gil_scoped_release nogil;
    for (py::ssize_t k = 0; k < n; ++k) {
      const int i = static_cast<int>(a(k)), j = static_cast<int>(b(k));
      if (lower_bound(P, i, j) > 0) continue;
      if (collide(P, i, j)) return k;
    }
    return -1;
  }

  // khoảng cách nhỏ nhất chính xác (nhánh-cận theo cầu bao rồi bao lồi): (d, chỉ số cặp) / (inf, -1)
  std::pair<double, int64_t> min_dist(const DblArr& L, const IdxArr& ia, const IdxArr& ib) {
    Placed P = place(L);
    const py::ssize_t n = check_pairs(ia, ib);
    auto a = ia.unchecked<1>();
    auto b = ib.unchecked<1>();
    py::gil_scoped_release nogil;
    double best = std::numeric_limits<double>::infinity();
    int64_t arg = -1;
    if (n == 0) return {best, arg};
    std::vector<double> lb(static_cast<size_t>(n));
    for (py::ssize_t k = 0; k < n; ++k) lb[k] = lower_bound(P, static_cast<int>(a(k)), static_cast<int>(b(k)));
    std::vector<int64_t> order(static_cast<size_t>(n));
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](int64_t x, int64_t y) { return lb[x] < lb[y]; });
    std::vector<std::pair<double, int64_t>> hd;
    for (int64_t o : order) {
      if (lb[o] >= best) break;
      const int i = static_cast<int>(a(o)), j = static_cast<int>(b(o));
      if (both_exact(i, j)) {
        const double d = dist(P, i, j, false);
        if (d < best) { best = d; arg = o; }
      } else {
        hd.emplace_back(dist(P, i, j, true), o);
      }
    }
    std::stable_sort(hd.begin(), hd.end(), [](const auto& x, const auto& y) { return x.first < y.first; });
    for (const auto& [h, o] : hd) {
      if (h >= best) break;
      const double d = dist(P, static_cast<int>(a(o)), static_cast<int>(b(o)), false);
      if (d < best) { best = d; arg = o; }
    }
    return {best, arg};
  }

 private:
  struct Placed {
    std::vector<coal::Transform3s> tf;
    std::vector<Vec3> C;
  };

  int push(const GeomPtr& shape, const GeomPtr& hull) {
    Geom G;
    G.shape = shape;
    G.hull = hull;
    G.exact_is_hull = (shape.get() == hull.get());
    shape->computeLocalAABB();
    if (hull.get() != shape.get()) hull->computeLocalAABB();
    G.c = shape->aabb_center;
    G.r = shape->aabb_radius;
    geoms_.push_back(G);
    return static_cast<int>(geoms_.size() - 1);
  }

  // như geom._as_convex_if_possible: mesh đã lồi -> dùng bao lồi làm hình chính xác (GJK thay cho duyệt cây tam giác)
  int push_mesh(const coal::BVHModelPtr_t& m) {
    m->buildConvexRepresentation(true);
    const double vm = std::abs(m->computeVolume());
    const double vh = std::abs(m->convex->computeVolume());
    GeomPtr c = m->convex;
    if (vh > 0 && std::abs(vm - vh) <= 1e-3 * vh) return push(c, c);
    return push(m, c);
  }

  static py::ssize_t check_pairs(const IdxArr& ia, const IdxArr& ib) {
    if (ia.ndim() != 1 || ib.ndim() != 1 || ia.size() != ib.size()) throw std::invalid_argument("ia, ib phải là mảng 1 chiều cùng độ dài");
    return ia.size();
  }

  Placed place(const DblArr& L) const {
    if (L.ndim() != 3 || L.shape(1) != 4 || L.shape(2) != 4) throw std::invalid_argument("L phải có dạng (n, 4, 4)");
    auto l = L.unchecked<3>();
    const py::ssize_t nl = L.shape(0);
    Placed P;
    P.tf.resize(bodies_.size());
    P.C.resize(bodies_.size());
    for (size_t i = 0; i < bodies_.size(); ++i) {
      const Body& B = bodies_[i];
      Mat4 T = B.T;
      if (B.link >= 0) {
        if (B.link >= nl) throw std::out_of_range("chỉ số khâu vượt L");
        Mat4 X;
        for (int r = 0; r < 4; ++r)
          for (int c = 0; c < 4; ++c) X(r, c) = l(B.link, r, c);
        T = X * B.T;
      }
      const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
      const Vec3 t = T.block<3, 1>(0, 3);
      P.tf[i] = coal::Transform3s(R, t);
      P.C[i] = R * geoms_[static_cast<size_t>(B.geom)].c + t;
    }
    return P;
  }

  double lower_bound(const Placed& P, int i, int j) const {
    return (P.C[i] - P.C[j]).norm() - geoms_[bodies_[i].geom].r - geoms_[bodies_[j].geom].r;
  }

  bool both_exact(int i, int j) const {
    return geoms_[bodies_[i].geom].exact_is_hull && geoms_[bodies_[j].geom].exact_is_hull;
  }

  double dist(const Placed& P, int i, int j, bool hull, coal::DistanceResult* out = nullptr) const {
    const Geom& A = geoms_[bodies_[i].geom];
    const Geom& B = geoms_[bodies_[j].geom];
    coal::DistanceResult local;
    coal::DistanceResult& rs = out ? *out : local;
    return coal::distance(hull ? A.hull.get() : A.shape.get(), P.tf[i], hull ? B.hull.get() : B.shape.get(), P.tf[j],
                          dreq_, rs);
  }

  bool collide(const Placed& P, int i, int j) const {
    if (!both_exact(i, j) && dist(P, i, j, true) > 0) return false;
    const Geom& A = geoms_[bodies_[i].geom];
    const Geom& B = geoms_[bodies_[j].geom];
    coal::CollisionResult r;
    coal::collide(A.shape.get(), P.tf[i], B.shape.get(), P.tf[j], creq_, r);
    return r.isCollision();
  }

  template <class T>
  static py::array to_arr(const std::vector<T>& v) {
    py::array_t<T> a(static_cast<py::ssize_t>(v.size()));
    std::copy(v.begin(), v.end(), a.mutable_data());
    return a;
  }

  static py::array to_arr3(const std::vector<Vec3>& v) {
    py::array_t<double> a({static_cast<py::ssize_t>(v.size()), static_cast<py::ssize_t>(3)});
    auto m = a.mutable_unchecked<2>();
    for (size_t i = 0; i < v.size(); ++i)
      for (int k = 0; k < 3; ++k) m(static_cast<py::ssize_t>(i), k) = v[i][k];
    return a;
  }

  std::vector<Geom> geoms_;
  std::vector<Body> bodies_;
  std::map<std::tuple<std::string, double, double, double>, int> mesh_cache_;
  coal::DistanceRequest dreq_;
  coal::CollisionRequest creq_;
};

}  // namespace

PYBIND11_MODULE(_geom_core, m) {
  m.doc() = "Lõi C++ (coal) của robot7dof_bridge.geom: khoảng cách / va chạm theo danh sách cặp";
  py::class_<Kernel>(m, "Kernel")
      .def(py::init<>())
      .def("add_primitive", &Kernel::add_primitive, py::arg("kind"), py::arg("dims"))
      .def("add_mesh_file", &Kernel::add_mesh_file, py::arg("path"), py::arg("scale"))
      .def("add_mesh", &Kernel::add_mesh, py::arg("vertices"), py::arg("triangles"))
      .def("geom_info", &Kernel::geom_info)
      .def("set_bodies", &Kernel::set_bodies, py::arg("geom"), py::arg("T"), py::arg("link"))
      .def("n_bodies", &Kernel::n_bodies)
      .def("distances", &Kernel::distances, py::arg("L"), py::arg("ia"), py::arg("ib"), py::arg("thr"))
      .def("clear_of", &Kernel::clear_of, py::arg("L"), py::arg("ia"), py::arg("ib"), py::arg("thr"))
      .def("first_collision", &Kernel::first_collision, py::arg("L"), py::arg("ia"), py::arg("ib"))
      .def("min_dist", &Kernel::min_dist, py::arg("L"), py::arg("ia"), py::arg("ib"))
      .def("box_distances", &Kernel::box_distances, py::arg("L"), py::arg("idx"), py::arg("half"), py::arg("T"),
           py::arg("thr"))
      .def("truncate_geoms", &Kernel::truncate_geoms, py::arg("n"))
      .def("n_geoms", &Kernel::n_geoms);
}
