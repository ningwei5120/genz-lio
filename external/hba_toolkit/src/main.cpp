#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "ba.hpp"
#include "io.hpp"
#include "loops.hpp"
#include "pgo.hpp"

namespace {

void usage() {
    std::fprintf(stderr,
        "hba - offline global optimization for LiDAR-inertial odometry exports\n"
        "\n"
        "commands:\n"
        "  pgo  --dir DIR [--poses P] [--loops L] [--out O]\n"
        "       batch pose-graph optimization (odometry + loop closures)\n"
        "  ba   --dir DIR [--poses P] [--out O]\n"
        "       [--voxel V] [--window W] [--stride S] [--levels N] [--points M] [--outer K]\n"
        "       windowed point-to-plane bundle adjustment (pose + point refinement)\n"
        "  run  --dir DIR [--poses P] [--voxel V] [--window W] [--stride S] [--levels N]\n"
        "       pgo then ba; writes pose_final.json\n"
        "\n"
        "DIR layout: pose.jsonl|pose.json, loops.jsonl (optional), pcd/XXXXXX.pcd\n"
        "Dense map rebuild: scripts/rebuild_dense_map.py (see scripts/run_pipeline.sh)\n");
}

std::string argStr(int argc, char **argv, const char *name, const std::string &def = "") {
    for (int i = 2; i + 1 < argc; ++i)
        if (std::strcmp(argv[i], name) == 0) return argv[i + 1];
    return def;
}

double argNum(int argc, char **argv, const char *name, double def) {
    const std::string v = argStr(argc, argv, name);
    return v.empty() ? def : std::stod(v);
}

int argInt(int argc, char **argv, const char *name, int def) {
    const std::string v = argStr(argc, argv, name);
    return v.empty() ? def : std::stoi(v);
}

std::string firstExisting(const std::string &dir, const std::vector<std::string> &names) {
    for (const auto &n : names) {
        const std::string p = dir + "/" + n;
        std::ifstream f(p);
        if (f.good()) return p;
    }
    return "";
}

void attachStamps(hba::Pose *poses, size_t n, const std::string &dir) {
    const std::string stamps_path = dir + "/stamps.txt";
    try {
        const auto stamps = hba::loadStamps(stamps_path);
        if (stamps.size() == n)
            for (size_t i = 0; i < n; ++i) poses[i].stamp = stamps[i];
    } catch (...) {
        // stamps are optional
    }
}

}  // namespace

int main(int argc, char **argv) {
    try {
        if (argc < 3) {
            usage();
            return 1;
        }
        const std::string cmd = argv[1];
        const std::string dir = argStr(argc, argv, "--dir", ".");

        std::string poses_path = argStr(argc, argv, "--poses");
        if (poses_path.empty()) poses_path = firstExisting(dir, {"pose.json", "pose.jsonl"});
        if (poses_path.empty())
            throw std::runtime_error("no pose file in " + dir + " (pose.json / pose.jsonl)");

        auto poses = hba::loadPoses(poses_path);
        attachStamps(poses.data(), poses.size(), dir);

        if (cmd == "loops") {
            hba::LoopDetectOptions opt;
            opt.min_gap = argInt(argc, argv, "--gap", opt.min_gap);
            opt.cand_radius = argNum(argc, argv, "--cand-radius", opt.cand_radius);
            opt.sc_thresh = argNum(argc, argv, "--sc-thresh", opt.sc_thresh);
            opt.max_candidates = argInt(argc, argv, "--max-candidates", opt.max_candidates);
            opt.fit_thresh = argNum(argc, argv, "--fit-thresh", opt.fit_thresh);
            opt.voxel = argNum(argc, argv, "--voxel", opt.voxel);
            opt.max_points = argInt(argc, argv, "--points", opt.max_points);
            opt.rings = argInt(argc, argv, "--rings", opt.rings);
            opt.sectors = argInt(argc, argv, "--sectors", opt.sectors);
            opt.max_radius = argNum(argc, argv, "--sc-radius", opt.max_radius);
            const auto loops = hba::detectLoops(dir + "/pcd", poses, opt);
            const std::string out = argStr(argc, argv, "--out", dir + "/loops.jsonl");
            hba::writeLoops(out, loops);
            std::printf("[hba] wrote %s\n", out.c_str());
            return 0;
        }

        if (cmd == "pgo" || cmd == "run") {
            const std::string loops_path = argStr(argc, argv, "--loops", dir + "/loops.jsonl");
            const auto loops = hba::loadLoops(loops_path);
            hba::PgoOptions opt;
            opt.odom_std_t = argNum(argc, argv, "--odom-std-t", opt.odom_std_t);
            opt.odom_std_r = argNum(argc, argv, "--odom-std-r", opt.odom_std_r);
            opt.loop_std_t = argNum(argc, argv, "--loop-std-t", opt.loop_std_t);
            opt.loop_std_r = argNum(argc, argv, "--loop-std-r", opt.loop_std_r);
            opt.huber_k = argNum(argc, argv, "--huber-k", opt.huber_k);
            poses = hba::runPgo(poses, loops, opt);
            const std::string out = (cmd == "pgo")
                ? argStr(argc, argv, "--out", dir + "/pose_pgo.json")
                : dir + "/pose_pgo.json";
            hba::writePoses(out, poses);
            std::printf("[hba] wrote %s\n", out.c_str());
            if (cmd == "pgo") return 0;
        }

        if (cmd == "ba" || cmd == "run") {
            hba::BaOptions opt;
            opt.voxel = argNum(argc, argv, "--voxel", opt.voxel);
            opt.window = argInt(argc, argv, "--window", opt.window);
            opt.stride = argInt(argc, argv, "--stride", opt.stride);
            opt.levels = argInt(argc, argv, "--levels", opt.levels);
            opt.outer_iters = argInt(argc, argv, "--outer", opt.outer_iters);
            opt.inner_iters = argInt(argc, argv, "--inner", opt.inner_iters);
            opt.points_per_frame = argInt(argc, argv, "--points", opt.points_per_frame);
            opt.max_plane_ratio = argNum(argc, argv, "--plane-ratio", opt.max_plane_ratio);
            opt.huber = argNum(argc, argv, "--ba-huber", opt.huber);
            poses = hba::runBa(dir + "/pcd", poses, opt);
            const std::string out = argStr(
                argc, argv, "--out", dir + (cmd == "run" ? "/pose_final.json" : "/pose_ba.json"));
            hba::writePoses(out, poses);
            std::printf("[hba] wrote %s\n", out.c_str());
            return 0;
        }

        usage();
        return 1;
    } catch (const std::exception &e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
