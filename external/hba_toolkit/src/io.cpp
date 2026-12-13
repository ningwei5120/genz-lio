#include "io.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include <filesystem>

#include <pcl/io/pcd_io.h>

namespace hba {

namespace {

// Minimal key extraction for the flat JSON objects written by the exporters.
double getNumber(const std::string &line, const std::string &key, double def) {
    const std::string pat = "\"" + key + "\"";
    size_t pos = line.find(pat);
    if (pos == std::string::npos) return def;
    pos = line.find(':', pos + pat.size());
    if (pos == std::string::npos) return def;
    const char *start = line.c_str() + pos + 1;
    char *end = nullptr;
    double v = std::strtod(start, &end);
    if (end == start) return def;
    return v;
}

std::vector<std::string> splitNonEmptyLines(const std::string &path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::vector<std::string> lines;
    std::string line;
    while (std::getline(f, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.find_first_not_of(" \t[]") == std::string::npos) continue;  // blank / bracket-only
        lines.push_back(line);
    }
    return lines;
}

}  // namespace

std::vector<Pose> loadPoses(const std::string &path) {
    std::vector<Pose> poses;
    for (const auto &line : splitNonEmptyLines(path)) {
        if (line.find("\"idx\"") == std::string::npos) continue;
        Pose p;
        p.idx = static_cast<int>(getNumber(line, "idx", poses.size()));
        p.t = Eigen::Vector3d(getNumber(line, "tx", 0), getNumber(line, "ty", 0),
                              getNumber(line, "tz", 0));
        Eigen::Quaterniond q(getNumber(line, "qw", 1), getNumber(line, "qx", 0),
                             getNumber(line, "qy", 0), getNumber(line, "qz", 0));
        p.q = q.normalized();
        poses.push_back(p);
    }
    if (poses.empty()) throw std::runtime_error("no poses parsed from " + path);
    std::sort(poses.begin(), poses.end(),
              [](const Pose &a, const Pose &b) { return a.idx < b.idx; });
    return poses;
}

std::vector<double> loadStamps(const std::string &path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open " + path);
    std::vector<double> stamps;
    double v;
    while (f >> v) stamps.push_back(v);
    return stamps;
}

std::vector<LoopEdge> loadLoops(const std::string &path) {
    std::vector<LoopEdge> loops;
    std::ifstream f(path);
    if (!f) return loops;  // loops are optional
    std::string line;
    while (std::getline(f, line)) {
        std::replace(line.begin(), line.end(), '[', ' ');
        std::replace(line.begin(), line.end(), ']', ' ');
        std::vector<double> v;
        std::stringstream ss(line);
        std::string tok;
        while (std::getline(ss, tok, ',')) {
            char *end = nullptr;
            const char *s = tok.c_str();
            double x = std::strtod(s, &end);
            if (end != s) v.push_back(x);
        }
        if (v.size() != 9) continue;
        LoopEdge e;
        e.from = static_cast<int>(v[0]);
        e.to = static_cast<int>(v[1]);
        e.t = Eigen::Vector3d(v[2], v[3], v[4]);
        Eigen::Quaterniond q(v[8], v[5], v[6], v[7]);  // qw, qx, qy, qz
        e.q = q.normalized();
        loops.push_back(e);
    }
    return loops;
}

void writePoses(const std::string &path, const std::vector<Pose> &poses) {
    std::ofstream f(path);
    if (!f) throw std::runtime_error("cannot write " + path);
    f.precision(12);
    f << "[\n";
    for (size_t i = 0; i < poses.size(); ++i) {
        const Pose &p = poses[i];
        f << "{\"idx\":" << p.idx
          << ",\"tx\":" << p.t.x() << ",\"ty\":" << p.t.y() << ",\"tz\":" << p.t.z()
          << ",\"qw\":" << p.q.w() << ",\"qx\":" << p.q.x()
          << ",\"qy\":" << p.q.y() << ",\"qz\":" << p.q.z() << "}"
          << (i + 1 < poses.size() ? ",\n" : "\n");
    }
    f << "]\n";
}

void writeLoops(const std::string &path, const std::vector<LoopEdge> &loops) {
    std::ofstream f(path);
    if (!f) throw std::runtime_error("cannot write " + path);
    f.precision(12);
    for (const auto &e : loops) {
        f << "[" << e.from << "," << e.to
          << "," << e.t.x() << "," << e.t.y() << "," << e.t.z()
          << "," << e.q.x() << "," << e.q.y() << "," << e.q.z() << "," << e.q.w() << "]\n";
    }
}

std::vector<std::string> listPcd(const std::string &dir) {
    std::vector<std::string> files;
    if (!std::filesystem::exists(dir)) return files;
    for (const auto &entry : std::filesystem::directory_iterator(dir)) {
        if (!entry.is_regular_file()) continue;
        if (entry.path().extension() != ".pcd") continue;
        files.push_back(entry.path().string());
    }
    std::sort(files.begin(), files.end());
    return files;
}

bool readPcd(const std::string &path, pcl::PointCloud<PointT>::Ptr &cloud) {
    cloud.reset(new pcl::PointCloud<PointT>());
    if (pcl::io::loadPCDFile<PointT>(path, *cloud) != 0) return false;
    return !cloud->empty();
}

}  // namespace hba
