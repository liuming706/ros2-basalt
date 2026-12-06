vcpkg_from_git(
    OUT_SOURCE_PATH SOURCE_PATH
    URL https://gitlab.com/VladyslavUsenko/basalt-headers.git
    REF aa441ba3e51050c47ba1902537792a2e4db7e43d
)

file(READ "${SOURCE_PATH}/include/basalt/camera/generic_camera.hpp" GENERIC_CAMERA)
string(REPLACE
    "#include <basalt/camera/kannala_brandt_camera4.hpp>"
    "#include <basalt/camera/kannala_brandt_camera4.hpp>\n#include <basalt/camera/mei_camera.hpp>"
    GENERIC_CAMERA "${GENERIC_CAMERA}")
string(REPLACE
    "PinholeCamera<Scalar>, PinholeRadtan8Camera<Scalar>>;"
    "PinholeCamera<Scalar>, PinholeRadtan8Camera<Scalar>,\n                   MeiCamera<Scalar>>;"
    GENERIC_CAMERA "${GENERIC_CAMERA}")
file(WRITE "${SOURCE_PATH}/include/basalt/camera/generic_camera.hpp" "${GENERIC_CAMERA}")

file(READ "${SOURCE_PATH}/include/basalt/serialization/headers_serialization.h" SERIALIZATION)
string(REPLACE
    "#include <basalt/camera/bal_camera.hpp>"
    "#include <basalt/camera/bal_camera.hpp>\n#include <basalt/camera/mei_camera.hpp>"
    SERIALIZATION "${SERIALIZATION}")
string(REPLACE
    "template <class Archive, class Scalar, int DIM, int ORDER>\ninline void save(Archive& ar,\n                 const basalt::RdSpline<DIM, ORDER, Scalar>& spline) {"
    "template <class Archive, class Scalar>\ninline void save(Archive& ar, const basalt::MeiCamera<Scalar>& cam) {\n  ar(cereal::make_nvp(\"fx\", cam.getParam()[0]),\n     cereal::make_nvp(\"fy\", cam.getParam()[1]),\n     cereal::make_nvp(\"cx\", cam.getParam()[2]),\n     cereal::make_nvp(\"cy\", cam.getParam()[3]),\n     cereal::make_nvp(\"xi\", cam.getParam()[4]),\n     cereal::make_nvp(\"k1\", cam.getParam()[5]),\n     cereal::make_nvp(\"k2\", cam.getParam()[6]),\n     cereal::make_nvp(\"p1\", cam.getParam()[7]),\n     cereal::make_nvp(\"p2\", cam.getParam()[8]));\n}\n\ntemplate <class Archive, class Scalar>\ninline void load(Archive& ar, basalt::MeiCamera<Scalar>& cam) {\n  Eigen::Matrix<Scalar, 9, 1> intr;\n  ar(cereal::make_nvp(\"fx\", intr[0]), cereal::make_nvp(\"fy\", intr[1]),\n     cereal::make_nvp(\"cx\", intr[2]), cereal::make_nvp(\"cy\", intr[3]),\n     cereal::make_nvp(\"xi\", intr[4]), cereal::make_nvp(\"k1\", intr[5]),\n     cereal::make_nvp(\"k2\", intr[6]), cereal::make_nvp(\"p1\", intr[7]),\n     cereal::make_nvp(\"p2\", intr[8]));\n  cam = basalt::MeiCamera<Scalar>(intr);\n}\n\ntemplate <class Archive, class Scalar, int DIM, int ORDER>\ninline void save(Archive& ar,\n                 const basalt::RdSpline<DIM, ORDER, Scalar>& spline) {"
    SERIALIZATION "${SERIALIZATION}")
file(WRITE "${SOURCE_PATH}/include/basalt/serialization/headers_serialization.h" "${SERIALIZATION}")

file(INSTALL "${CURRENT_PORT_DIR}/mei_camera.hpp"
     DESTINATION "${SOURCE_PATH}/include/basalt/camera")

vcpkg_cmake_configure(
    SOURCE_PATH "${SOURCE_PATH}"
    OPTIONS
        -DBUILD_TESTING=OFF
)

vcpkg_cmake_install()
vcpkg_cmake_config_fixup(CONFIG_PATH lib/cmake/basalt-headers)

file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug" "${CURRENT_PACKAGES_DIR}/lib")
file(INSTALL "${CURRENT_PORT_DIR}/usage" DESTINATION "${CURRENT_PACKAGES_DIR}/share/${PORT}")
vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE")
