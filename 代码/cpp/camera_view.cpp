// Standalone USB preview. No ROS or simulation dependencies.
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

int main(int argc, char** argv) try {
    if (argc < 3 || argc > 5) {
        std::cerr << "camera_view camera /dev/video0 [--headless] [--save-first]\n"
                     "camera_view replay path/to/video [--headless] [--save-first]\n";
        return 2;
    }
    bool live = std::string(argv[1]) == "camera";
    if (!live && std::string(argv[1]) != "replay") throw std::invalid_argument("Use camera or replay");
    bool headless = false, saveFirst = false;
    for (int i = 3; i < argc; ++i) {
        std::string option(argv[i]);
        if (option == "--headless") headless = true;
        else if (option == "--save-first") saveFirst = true;
        else throw std::invalid_argument("Unknown option " + option);
    }
    if (!headless && !std::getenv("DISPLAY") && !std::getenv("WAYLAND_DISPLAY"))
        throw std::runtime_error("No desktop. Use --headless --save-first.");
    cv::VideoCapture source(argv[2], live ? cv::CAP_V4L2 : cv::CAP_ANY);
    if (!source.isOpened()) throw std::runtime_error(std::string("Cannot open ") + argv[2]);
    const std::string mode = live ? "LIVE USB" : "REPLAY";
    const double fps = source.get(cv::CAP_PROP_FPS);
    const int delay = live || fps < 1 || fps > 1000 ? 1 : cvRound(1000 / fps);
    const auto start = Clock::now();
    int count = 0;
    cv::Mat frame;
    while (true) {
        if (!source.read(frame) || frame.empty()) {
            if (live || count == 0) throw std::runtime_error("Frame unavailable. Check camera or video.");
            break;
        }
        ++count;
        if (count == 1) std::cout << mode << " " << frame.cols << "x" << frame.rows
                                  << " reported_fps=" << fps << std::endl;
        cv::putText(frame, mode + "  #" + std::to_string(count) + "  S save  Q quit",
                    {8,26}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0,255,0}, 2);
        int key = -1;
        if (!headless) {
            cv::imshow(mode, frame);
            key = cv::waitKey(delay) & 255;
        }
        if ((count == 1 && saveFirst) || key == 's' || key == 'S') {
            fs::path folder = fs::path("复现结果") / "相机";
            fs::create_directories(folder);
            const auto id = std::chrono::system_clock::now().time_since_epoch().count();
            fs::path file = folder / ((live ? "usb_" : "replay_") + std::to_string(id) + ".png");
            if (!cv::imwrite(file.string(),frame)) throw std::runtime_error("Snapshot write failed");
            std::cout << "Saved " << file.string() << std::endl;
        }
        if (key == 'q' || key == 'Q' || key == 27 || (headless && live && count >= 60)) break;
    }
    std::cout << "frames=" << count;
    if (live) {
        const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
        std::cout << " measured_fps=" << count / elapsed;
    }
    std::cout << std::endl;
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
