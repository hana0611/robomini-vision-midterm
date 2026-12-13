// Blue light patterns and calibrated pose for the RoboMini simulator.
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

namespace py = pybind11;
using cv::Point2d;
using Doubles = py::array_t<double, py::array::c_style | py::array::forcecast>;
using Pixels = py::array_t<unsigned char, py::array::c_style>;

struct Bar {
    Point2d center;
    Point2d axis;
};

static std::vector<Bar> findBars(const cv::Mat& mask, double fx) {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::vector<Bar> bars;
    for (const auto& contour : contours) {
        double area = cv::contourArea(contour);
        if (area <= 12 || area >= 0.0015 * fx * fx) continue;
        auto rect = cv::minAreaRect(contour);
        double width = rect.size.width, height = rect.size.height;
        double length = std::max(width, height), thickness = std::min(width, height);
        if (thickness < 2 || length <= 1.3 * thickness || length >= 4.5 * thickness ||
            length <= 0.006 * fx || length >= 0.038 * fx) continue;
        auto m = cv::moments(contour);
        if (!m.m00) continue;
        double angle = (rect.angle + (height > width ? 90.0 : 0.0)) * CV_PI / 180.0;
        bars.push_back({{m.m10 / m.m00, m.m01 / m.m00}, {std::cos(angle), std::sin(angle)}});
    }
    return bars;
}

static bool validPattern(const std::vector<Bar>& bars, Point2d center, double fx) {
    std::vector<double> angles;
    double smallest = fx, largest = 0;
    for (const auto& bar : bars) {
        Point2d offset = bar.center - center;
        double radius = cv::norm(offset);
        if (radius < 0.014 * fx || radius > 0.038 * fx) return false;
        smallest = std::min(smallest, radius);
        largest = std::max(largest, radius);
        angles.push_back(std::atan2(offset.y, offset.x));
    }
    if (bars.size() == 2) {
        // Midpoint-based vectors are always opposite. Use independently measured axes.
        return std::abs(bars[0].axis.dot(bars[1].axis)) >= 0.8;
    }
    if (largest > 1.6 * smallest) return false;
    std::sort(angles.begin(), angles.end());
    angles.push_back(angles.front() + 2 * CV_PI);
    for (size_t i = 1; i < angles.size(); ++i) {
        if (std::abs(angles[i] - angles[i-1] - CV_PI / 2) > 0.5) return false;
    }
    return true;
}

static py::tuple detect(Pixels image, double fx, int vmin, int smin, int low, int high) {
    if (image.ndim() != 3 || image.shape(2) != 3 || image.size() == 0 ||
        !std::isfinite(fx) || fx <= 0) throw std::invalid_argument("Expected BGR image and positive fx");
    int h = image.shape(0), w = image.shape(1);
    cv::Mat src(h, w, CV_8UC3, const_cast<unsigned char*>(image.data()));
    Pixels mask({h,w});
    cv::Mat output(h, w, CV_8U, mask.mutable_data()), hsv;
    cv::cvtColor(src, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, cv::Scalar(low,smin,vmin), cv::Scalar(high,255,255), output);
    auto bars = findBars(output, fx);
    std::vector<bool> visited(bars.size());
    py::list groups;
    for (size_t start = 0; start < bars.size(); ++start) {
        if (visited[start]) continue;
        visited[start] = true;
        std::vector<Bar> group{bars[start]};
        for (size_t i = 0; i < group.size(); ++i) {
            for (size_t j = 0; j < bars.size(); ++j) {
                if (!visited[j] && cv::norm(group[i].center - bars[j].center) < 0.075 * fx) {
                    visited[j] = true;
                    group.push_back(bars[j]);
                }
            }
        }
        if (group.size() != 2 && group.size() != 4) continue;
        Point2d center;
        for (auto& bar : group) center += bar.center;
        center *= 1.0 / group.size();
        if (!validPattern(group, center, fx)) continue;
        Doubles points({static_cast<int>(group.size()),2}), centroid(2);
        for (size_t i = 0; i < group.size(); ++i) {
            points.mutable_at(i,0) = group[i].center.x;
            points.mutable_at(i,1) = group[i].center.y;
        }
        centroid.mutable_at(0) = center.x;
        centroid.mutable_at(1) = center.y;
        py::dict result;
        result["points"] = points;
        result["centre"] = centroid;
        result["state"] = group.size() == 4 ? "PENDING" : "ACTIVE";
        groups.append(result);
    }
    return py::make_tuple(mask, groups);
}

static py::object pose(Doubles points, Doubles k, Doubles distortion, double radius) {
    if (points.ndim()!=2 || points.shape(0)!=4 || points.shape(1)!=2 ||
        k.ndim()!=2 || k.shape(0)!=3 || k.shape(1)!=3 || radius<=0)
        throw std::invalid_argument("Expected four 2D points and 3x3 intrinsics");
    cv::Mat camera(3, 3, CV_64F, const_cast<double*>(k.data()));
    cv::Mat dist(1, distortion.size(), CV_64F, const_cast<double*>(distortion.data()));
    std::vector<Point2d> uv;
    Point2d center;
    for (int i = 0; i < 4; ++i) {
        uv.emplace_back(points.at(i,0), points.at(i,1));
        center += uv.back() * 0.25;
    }
    auto angle = [center](Point2d p) { return std::atan2(p.y-center.y, p.x-center.x); };
    std::sort(uv.begin(), uv.end(), [&](auto a, auto b){ return angle(a) < angle(b); });
    std::vector<cv::Point3d> model{{radius,0,0},{0,radius,0},{-radius,0,0},{0,-radius,0}};
    cv::Vec3d rv, tv;
    if (!cv::solvePnP(model, uv, camera, dist, rv, tv) || tv[2]<0.5 || tv[2]>5)
        return py::none();
    std::vector<Point2d> projected;
    cv::projectPoints(model, rv, tv, camera, dist, projected);
    double error = cv::norm(uv, projected) / std::sqrt(uv.size());
    if (!std::isfinite(error) || error>3) return py::none();
    Doubles rotation(3), translation(3);
    std::copy_n(rv.val, 3, rotation.mutable_data());
    std::copy_n(tv.val, 3, translation.mutable_data());
    return py::make_tuple(rotation, translation, error);
}

PYBIND11_MODULE(nova_cv, module) {
    module.def("detect", &detect);
    module.def("pose", &pose);
}
