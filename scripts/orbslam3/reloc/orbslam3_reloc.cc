// orbslam3_reloc.cc - headless ORB-SLAM3 monocular driver for multi-session relocalization experiments.
//
// Based on the team driver scripts/orbslam3/driver/orbslam3_tum.cc of oToTak/slam-project-methods (MIT),
// written against ORB-SLAM3 commit 4452a3c.
//
// Several sequences are run as consecutive SESSIONS of one ORB-SLAM3 process: after each sequence
// System::ChangeDataset() starts a new map in the atlas (the multi-session mode used by the upstream EuRoC examples).
// A later session starts its own map and, when place recognition finds a place of an earlier session, ORB-SLAM3
// merges the two maps; from then on the session is localised in the earlier map's frame.
// Why not save/load the atlas to disk (System.SaveAtlasToFile / LoadAtlasFromFile): on this commit saving crashed in
// Map::PreSave (MapPoint::isBad() on a dangling MapPoint pointer) for UCU seq02, also with only the biggest map kept,
// so serialisation is not reliable here. The in-process sessions use the same place recognition and merging code.
//
// Per-frame log of the ONLINE tracking result: session, state, id and keyframe count of the active map, and the pose
// returned by TrackMonocular at that moment (not the later-optimised trajectory). The atlas and its maps are private
// members of ORB_SLAM3::System; they are read via '#define private public' (read-only, the algorithm is unchanged).
//
// Usage:
//   orbslam3_reloc VOCAB SETTINGS FRAMES_OUT SEQ_DIR [SEQ_DIR ...] [--pace F]
// FRAMES_OUT: one line per frame
//   session idx t_rel_s state map_id map_kfs [tx ty tz qx qy qz qw]
//   t_rel_s is relative to the first frame of the session; the pose (T_w_c of the active map) only when state is OK=2;
//   states (Tracking.h): 1 NOT_INITIALIZED 2 OK 3 RECENTLY_LOST 4 LOST.
//   A jump of map_kfs by (most of) the size of an earlier session's map marks the merge with it.
// stdout: RELOC_SESSION / RELOC_PROGRESS / RELOC_MAPS lines (map id:keyframes for every map in the atlas).

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <execinfo.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs/imgcodecs.hpp>

#define private public
#define protected public
#include "System.h"
#include "Atlas.h"
#include "Map.h"
#undef private
#undef protected

namespace {

// Session k is given times t_rel + k * SESSION_OFFSET_S, so ORB-SLAM3 always sees increasing timestamps.
const double SESSION_OFFSET_S = 10000.0;

void segv_handler(int sig)
{
    void *frames[64];
    const int n = backtrace(frames, 64);
    const char msg[] = "RELOC_CRASH backtrace:\n";
    (void)!write(2, msg, sizeof(msg) - 1);
    backtrace_symbols_fd(frames, n, 2);
    std::signal(sig, SIG_DFL);
    std::raise(sig);
}

struct FrameEntry {
    long double t;
    std::string path;
};

bool load_frames(const std::string &seq_dir, std::vector<FrameEntry> &out)
{
    std::ifstream f((seq_dir + "/rgb.txt").c_str());
    if (!f)
        return false;
    std::string line;
    while (std::getline(f, line)) {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ss(line);
        std::string ts, rel;
        if (!(ss >> ts >> rel))
            continue;
        out.push_back({std::strtold(ts.c_str(), nullptr), (!rel.empty() && rel[0] == '/') ? rel : seq_dir + "/" + rel});
    }
    return !out.empty();
}

std::string map_list(ORB_SLAM3::System &slam)
{
    std::ostringstream s;
    std::vector<ORB_SLAM3::Map *> maps = slam.mpAtlas->GetAllMaps();
    for (size_t i = 0; i < maps.size(); ++i)
        s << (i ? "," : "") << maps[i]->GetId() << ":" << maps[i]->KeyFramesInMap();
    return s.str();
}

}  // namespace

int main(int argc, char **argv)
{
    std::signal(SIGSEGV, segv_handler);
    std::vector<std::string> pos;
    double pace = 0.0;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--pace" && i + 1 < argc)
            pace = std::atof(argv[++i]);
        else
            pos.push_back(a);
    }
    if (pos.size() < 4) {
        std::cerr << "usage: orbslam3_reloc VOCAB SETTINGS FRAMES_OUT SEQ_DIR [SEQ_DIR ...] [--pace F]\n";
        return 2;
    }
    const std::string vocab = pos[0], settings = pos[1], frames_out = pos[2];
    std::vector<std::vector<FrameEntry>> sessions;
    for (size_t k = 3; k < pos.size(); ++k) {
        sessions.emplace_back();
        if (!load_frames(pos[k], sessions.back())) {
            std::cerr << "ERROR: cannot read " << pos[k] << "/rgb.txt\n";
            return 3;
        }
    }
    std::ofstream out(frames_out.c_str());
    if (!out) {
        std::cerr << "ERROR: cannot write " << frames_out << "\n";
        return 3;
    }
    out << "# session idx t_rel_s state map_id map_kfs tx ty tz qx qy qz qw\n" << std::setprecision(9);

    ORB_SLAM3::System SLAM(vocab, settings, ORB_SLAM3::System::MONOCULAR, false);

    for (size_t k = 0; k < sessions.size(); ++k) {
        const std::vector<FrameEntry> &frames = sessions[k];
        if (k > 0)
            SLAM.ChangeDataset();   // new map for the new session; earlier maps stay in the atlas
        std::cout << "RELOC_SESSION " << k << " " << pos[3 + k] << " frames=" << frames.size()
                  << " maps=" << map_list(SLAM) << std::endl;
        const long double t0 = frames.front().t;
        std::map<int, size_t> hist;
        for (size_t ni = 0; ni < frames.size(); ++ni) {
            cv::Mat im = cv::imread(frames[ni].path, cv::IMREAD_UNCHANGED);
            if (im.empty()) {
                std::cerr << "ERROR: cannot read image " << frames[ni].path << "\n";
                return 3;
            }
            const double t = static_cast<double>(frames[ni].t - t0);
            const auto t1 = std::chrono::steady_clock::now();
            Sophus::SE3f Tcw = SLAM.TrackMonocular(im, t + k * SESSION_OFFSET_S);
            const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
            const int st = SLAM.GetTrackingState();
            ++hist[st];
            ORB_SLAM3::Map *cur = SLAM.mpAtlas->GetCurrentMap();
            out << k << " " << ni << " " << t << " " << st << " " << (cur ? (long)cur->GetId() : -1L) << " "
                << (cur ? (long)cur->KeyFramesInMap() : 0L);
            if (st == 2) {
                const Sophus::SE3f Twc = Tcw.inverse();
                const Eigen::Vector3f p = Twc.translation();
                const Eigen::Quaternionf q = Twc.unit_quaternion();
                out << " " << p.x() << " " << p.y() << " " << p.z() << " " << q.x() << " " << q.y() << " " << q.z()
                    << " " << q.w();
            }
            out << "\n";
            if (pace > 0.0 && ni + 1 < frames.size()) {
                const double period = static_cast<double>(frames[ni + 1].t - frames[ni].t) / pace;
                if (dt < period)
                    std::this_thread::sleep_for(std::chrono::duration<double>(period - dt));
            }
            if ((ni + 1) % 1000 == 0)
                std::cout << "RELOC_PROGRESS session=" << k << " " << ni + 1 << "/" << frames.size() << " state=" << st
                          << " maps=" << map_list(SLAM) << std::endl;
        }
        std::ostringstream h;
        for (auto it = hist.begin(); it != hist.end(); ++it)
            h << (it == hist.begin() ? "" : ",") << it->first << ":" << it->second;
        std::cout << "RELOC_STATS session=" << k << " state_hist=" << h.str() << " maps=" << map_list(SLAM) << std::endl;
    }
    out.close();
    std::cout << "RELOC_MAPS end " << map_list(SLAM) << std::endl;

    // Final (optimised) keyframes of every map: FRAMES_OUT.kf, one line per keyframe
    //   map_id kf_id session t_rel_s tx ty tz qx qy qz qw   (T_w_c in that map's frame)
    // After a merge, keyframes of both sessions are in one map and one frame: the evaluation aligns session 0 to GT
    // and applies the same transform to session 1.
    SLAM.mpLocalMapper->RequestFinish();
    SLAM.mpLoopCloser->RequestFinish();
    for (int i = 0; i < 24000; ++i) {   // let a running loop closure / global BA finish (max 120 s)
        if (SLAM.mpLocalMapper->isFinished() && SLAM.mpLoopCloser->isFinished() && !SLAM.mpLoopCloser->isRunningGBA())
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    std::ofstream kf((frames_out + ".kf").c_str());
    kf << "# map_id kf_id session t_rel_s tx ty tz qx qy qz qw\n" << std::setprecision(9);
    for (ORB_SLAM3::Map *m : SLAM.mpAtlas->GetAllMaps()) {
        for (ORB_SLAM3::KeyFrame *k : m->GetAllKeyFrames()) {
            if (!k || k->isBad())
                continue;
            const int session = static_cast<int>(k->mTimeStamp / SESSION_OFFSET_S + 0.5);
            const Sophus::SE3f Twc = k->GetPoseInverse();
            const Eigen::Vector3f p = Twc.translation();
            const Eigen::Quaternionf q = Twc.unit_quaternion();
            kf << m->GetId() << " " << k->mnId << " " << session << " " << k->mTimeStamp - session * SESSION_OFFSET_S
               << " " << p.x() << " " << p.y() << " " << p.z() << " " << q.x() << " " << q.y() << " " << q.z() << " "
               << q.w() << "\n";
        }
    }
    kf.close();
    std::cout << "RELOC_DONE" << std::endl;
    std::cout.flush();
    std::_Exit(0);   // skip Shutdown()/destructors: they can crash on this commit and nothing else needs saving
}
