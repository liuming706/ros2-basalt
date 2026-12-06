#pragma once

#include <basalt/camera/camera_static_assert.hpp>
#include <basalt/utils/sophus_utils.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <type_traits>

namespace basalt {

/// Mei/Mei-Rives unified omnidirectional camera with radtan distortion.
/// Parameters are [fx, fy, cx, cy, xi, k1, k2, p1, p2].
template <typename Scalar_ = double>
class MeiCamera {
 public:
  using Scalar = Scalar_;
  static constexpr int N = 9;
  using Vec2 = Eigen::Matrix<Scalar, 2, 1>;
  using Vec4 = Eigen::Matrix<Scalar, 4, 1>;
  using VecN = Eigen::Matrix<Scalar, N, 1>;
  using Mat23 = Eigen::Matrix<Scalar, 2, 3>;
  using Mat22 = Eigen::Matrix<Scalar, 2, 2>;
  using Mat24 = Eigen::Matrix<Scalar, 2, 4>;
  using Mat2N = Eigen::Matrix<Scalar, 2, N>;
  using Mat32 = Eigen::Matrix<Scalar, 3, 2>;
  using Mat34 = Eigen::Matrix<Scalar, 3, 4>;

  MeiCamera() { param_.setZero(); }
  explicit MeiCamera(const VecN& p) : param_(p) {}

  template <class Scalar2>
  MeiCamera<Scalar2> cast() const {
    return MeiCamera<Scalar2>(param_.template cast<Scalar2>());
  }

  static std::string getName() { return "mei"; }

  template <class P, class U, class JP = std::nullptr_t,
            class JI = std::nullptr_t>
  inline bool project(const Eigen::MatrixBase<P>& p3d,
                      Eigen::MatrixBase<U>& proj, JP d_proj_d_p3d = nullptr,
                      JI d_proj_d_param = nullptr) const {
    checkProjectionDerivedTypes<P, U, JP, JI, N>();
    const typename EvalOrReference<P>::Type p(p3d);
    const Scalar x = p[0], y = p[1], z = p[2];
    const Scalar r = std::sqrt(x * x + y * y + z * z);
    const Scalar den = z + param_[4] * r;
    if (!(r > Scalar(0) && den > Scalar(0))) {
      proj.setZero();
      if constexpr (!std::is_same_v<JP, std::nullptr_t>) {
        BASALT_ASSERT(d_proj_d_p3d);
        d_proj_d_p3d->setZero();
      }
      if constexpr (!std::is_same_v<JI, std::nullptr_t>) {
        BASALT_ASSERT(d_proj_d_param);
        d_proj_d_param->setZero();
      }
      return false;
    }

    const Vec2 q(x / den, y / den);
    Vec2 d;
    Mat22 Jq;
    Mat24 Jd;
    distortion(q, d, &Jq, &Jd);
    proj[0] = param_[0] * d[0] + param_[2];
    proj[1] = param_[1] * d[1] + param_[3];

    if constexpr (!std::is_same_v<JP, std::nullptr_t>) {
      BASALT_ASSERT(d_proj_d_p3d);
      const Scalar den2 = den * den;
      Mat23 Jq_p;
      Jq_p(0, 0) = (den - param_[4] * x * x / r) / den2;
      Jq_p(0, 1) = -param_[4] * x * y / (r * den2);
      Jq_p(0, 2) = -x * (Scalar(1) + param_[4] * z / r) / den2;
      Jq_p(1, 0) = Jq_p(0, 1);
      Jq_p(1, 1) = (den - param_[4] * y * y / r) / den2;
      Jq_p(1, 2) = -y * (Scalar(1) + param_[4] * z / r) / den2;
      const Mat23 J = Jq * Jq_p;
      d_proj_d_p3d->setZero();
      d_proj_d_p3d->template leftCols<3>().row(0) = param_[0] * J.row(0);
      d_proj_d_p3d->template leftCols<3>().row(1) = param_[1] * J.row(1);
    } else {
      UNUSED(d_proj_d_p3d);
    }

    if constexpr (!std::is_same_v<JI, std::nullptr_t>) {
      BASALT_ASSERT(d_proj_d_param);
      d_proj_d_param->setZero();
      (*d_proj_d_param)(0, 0) = d[0];
      (*d_proj_d_param)(0, 2) = Scalar(1);
      (*d_proj_d_param)(1, 1) = d[1];
      (*d_proj_d_param)(1, 3) = Scalar(1);
      const Vec2 dq_dxi(-x * r / (den * den), -y * r / (den * den));
      const Vec2 dd_dxi = Jq * dq_dxi;
      (*d_proj_d_param)(0, 4) = param_[0] * dd_dxi[0];
      (*d_proj_d_param)(1, 4) = param_[1] * dd_dxi[1];
      for (int j = 0; j < 4; ++j) {
        (*d_proj_d_param)(0, 5 + j) = param_[0] * Jd(0, j);
        (*d_proj_d_param)(1, 5 + j) = param_[1] * Jd(1, j);
      }
    } else {
      UNUSED(d_proj_d_param);
    }
    return true;
  }

  template <class U, class P, class JU = std::nullptr_t,
            class JI = std::nullptr_t>
  inline bool unproject(const Eigen::MatrixBase<U>& proj,
                        Eigen::MatrixBase<P>& p3d, JU d_p3d_d_proj = nullptr,
                        JI d_p3d_d_param = nullptr) const {
    checkUnprojectionDerivedTypes<U, P, JU, JI, N>();
    const typename EvalOrReference<U>::Type uv(proj);
    p3d.setZero();
    if (param_[0] == Scalar(0) || param_[1] == Scalar(0)) {
      if constexpr (!std::is_same_v<JU, std::nullptr_t>) {
        BASALT_ASSERT(d_p3d_d_proj);
        d_p3d_d_proj->setZero();
      }
      if constexpr (!std::is_same_v<JI, std::nullptr_t>) {
        BASALT_ASSERT(d_p3d_d_param);
        d_p3d_d_param->setZero();
      }
      return false;
    }

    const Vec2 m((uv[0] - param_[2]) / param_[0],
                 (uv[1] - param_[3]) / param_[1]);
    Vec2 q = m;
    bool converged = false;
    for (int i = 0; i < 15; ++i) {
      Vec2 d;
      Mat22 Jq;
      Mat24 Jd;
      distortion(q, d, &Jq, &Jd);
      if (std::abs(Jq.determinant()) <= Scalar(1e-15)) break;
      const Vec2 step = Jq.inverse() * (d - m);
      q -= step;
      if (step.squaredNorm() < Scalar(1e-13)) {
        converged = true;
        break;
      }
    }

    Vec2 d;
    Mat22 Jq;
    Mat24 Jd;
    distortion(q, d, &Jq, &Jd);
    const Scalar r2 = q.squaredNorm();
    const Scalar xi = param_[4];
    const Scalar disc = Scalar(1) + (Scalar(1) - xi * xi) * r2;
    const bool valid = converged && disc >= Scalar(0);
    const Scalar s = std::sqrt(std::max(disc, Scalar(0)));
    const Scalar den = Scalar(1) + r2;
    const Scalar k = (xi + s) / den;
    p3d[0] = k * q[0];
    p3d[1] = k * q[1];
    p3d[2] = k - xi;

    if constexpr (!std::is_same_v<JU, std::nullptr_t> ||
                  !std::is_same_v<JI, std::nullptr_t>) {
      if (!valid || s == Scalar(0) ||
          std::abs(Jq.determinant()) <= Scalar(1e-15)) {
        if constexpr (!std::is_same_v<JU, std::nullptr_t>) {
          BASALT_ASSERT(d_p3d_d_proj);
          d_p3d_d_proj->setZero();
        }
        if constexpr (!std::is_same_v<JI, std::nullptr_t>) {
          BASALT_ASSERT(d_p3d_d_param);
          d_p3d_d_param->setZero();
        }
        return valid;
      }
      const Scalar dk = ((Scalar(1) - xi * xi) / (Scalar(2) * s) * den -
                         (xi + s)) /
                        (den * den);
      Mat32 Jp_q;
      Jp_q(0, 0) = k + Scalar(2) * q[0] * q[0] * dk;
      Jp_q(0, 1) = Scalar(2) * q[0] * q[1] * dk;
      Jp_q(1, 0) = Jp_q(0, 1);
      Jp_q(1, 1) = k + Scalar(2) * q[1] * q[1] * dk;
      Jp_q(2, 0) = Scalar(2) * q[0] * dk;
      Jp_q(2, 1) = Scalar(2) * q[1] * dk;
      const Mat32 Jp_m = Jp_q * Jq.inverse();
      if constexpr (!std::is_same_v<JU, std::nullptr_t>) {
        BASALT_ASSERT(d_p3d_d_proj);
        d_p3d_d_proj->setZero();
        d_p3d_d_proj->template topRows<3>().col(0) =
            Jp_m.col(0) / param_[0];
        d_p3d_d_proj->template topRows<3>().col(1) =
            Jp_m.col(1) / param_[1];
      } else {
        UNUSED(d_p3d_d_proj);
      }
      if constexpr (!std::is_same_v<JI, std::nullptr_t>) {
        BASALT_ASSERT(d_p3d_d_param);
        d_p3d_d_param->setZero();
        d_p3d_d_param->setZero();
        d_p3d_d_param->template topRows<3>().col(0) =
            -Jp_m.col(0) * m[0] / param_[0];
        d_p3d_d_param->template topRows<3>().col(1) =
            -Jp_m.col(1) * m[1] / param_[1];
        d_p3d_d_param->template topRows<3>().col(2) =
            -Jp_m.col(0) / param_[0];
        d_p3d_d_param->template topRows<3>().col(3) =
            -Jp_m.col(1) / param_[1];
        const Mat34 Jp_d = -Jp_m * Jd;
        for (int j = 0; j < 4; ++j) {
          d_p3d_d_param->template topRows<3>().col(5 + j) = Jp_d.col(j);
        }
        const Scalar dk_dxi = ((Scalar(1) - xi * xi) / (Scalar(2) * s)) /
                                  den -
                              Scalar(2) * xi * (xi + s) / (den * den);
        d_p3d_d_param->template topRows<3>().col(4)
            << q[0] * dk_dxi, q[1] * dk_dxi, dk_dxi - Scalar(1);
      } else {
        UNUSED(d_p3d_d_param);
      }
    } else {
      UNUSED(d_p3d_d_proj);
      UNUSED(d_p3d_d_param);
    }
    return valid;
  }

  inline void setFromInit(const Vec4& init) {
    param_.template head<4>() = init;
    param_.template tail<5>().setZero();
  }
  void operator+=(const VecN& inc) { param_ += inc; }
  const VecN& getParam() const { return param_; }

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

 private:
  void distortion(const Vec2& q, Vec2& d, Mat22* Jq, Mat24* Jparam) const {
    const Scalar x = q[0], y = q[1], r2 = x * x + y * y;
    const Scalar a = Scalar(1) + param_[5] * r2 + param_[6] * r2 * r2;
    d[0] = x * a + Scalar(2) * param_[7] * x * y +
           param_[8] * (r2 + Scalar(2) * x * x);
    d[1] = y * a + param_[7] * (r2 + Scalar(2) * y * y) +
           Scalar(2) * param_[8] * x * y;
    if (Jq) {
      const Scalar b = param_[5] + Scalar(2) * param_[6] * r2;
      (*Jq)(0, 0) = a + Scalar(2) * x * x * b + Scalar(2) * param_[7] * y +
                    Scalar(6) * param_[8] * x;
      (*Jq)(0, 1) = Scalar(2) * x * y * b + Scalar(2) * param_[7] * x +
                    Scalar(2) * param_[8] * y;
      (*Jq)(1, 0) = Scalar(2) * x * y * b + Scalar(2) * param_[7] * x +
                    Scalar(2) * param_[8] * y;
      (*Jq)(1, 1) = a + Scalar(2) * y * y * b + Scalar(6) * param_[7] * y +
                    Scalar(2) * param_[8] * x;
    }
    if (Jparam) {
      (*Jparam)(0, 0) = x * r2;
      (*Jparam)(1, 0) = y * r2;
      (*Jparam)(0, 1) = x * r2 * r2;
      (*Jparam)(1, 1) = y * r2 * r2;
      (*Jparam)(0, 2) = Scalar(2) * x * y;
      (*Jparam)(1, 2) = r2 + Scalar(2) * y * y;
      (*Jparam)(0, 3) = r2 + Scalar(2) * x * x;
      (*Jparam)(1, 3) = Scalar(2) * x * y;
    }
  }
  VecN param_;
};

}  // namespace basalt
