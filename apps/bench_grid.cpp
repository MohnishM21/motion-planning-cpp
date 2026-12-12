// Runs grid search on the Moving AI benchmark sets.
//
//   bench_grid <movingai dir> <out.csv> <summary.json> [every] [threads] [sets...] [--time-only]
//
// Every scenario: A* and JPS are checked against the published optimal length and their
// paths are validated. Every `every`-th scenario: all algorithms are timed and written as a
// CSV row. With --time-only, only the timed scenarios are checked (a quick run; the summary
// then covers those alone). Each query runs single-threaded; maps are spread over `threads`
// workers.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "mp/grid_search.hpp"

namespace fs = std::filesystem;

namespace {

struct Job {
    std::string set;
    fs::path scen;
};

struct Verify {
    long scenarios = 0, astar_bad = 0, jps_bad = 0, invalid = 0;
    double astar_max_err = 0.0, jps_max_err = 0.0;
    std::vector<std::string> examples;
};

const double TOL = 1e-4;  // published lengths carry 8 decimals

double ms_since(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

}  // namespace

int main(int argc, char** argv) {
    std::vector<std::string> args;
    bool time_only = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--time-only") time_only = true;
        else args.push_back(a);
    }
    if (args.size() < 3) {
        std::cerr << "usage: bench_grid <movingai dir> <out.csv> <summary.json> [every] [threads] [sets...]"
                     " [--time-only]\n";
        return 2;
    }
    const fs::path root = args[0];
    const std::string out_csv = args[1], out_json = args[2];
    const int every = args.size() > 3 ? std::stoi(args[3]) : 10;
    const int threads = args.size() > 4 ? std::stoi(args[4]) : 8;
    if (time_only && every <= 0) {
        std::cerr << "--time-only needs every > 0\n";
        return 2;
    }
    std::vector<std::string> sets(args.begin() + std::min<size_t>(5, args.size()), args.end());
    if (sets.empty()) sets = {"street", "maze", "dao"};

    std::vector<Job> jobs;
    for (const auto& s : sets)
        for (const auto& e : fs::directory_iterator(root / s))
            if (e.path().extension() == ".scen") jobs.push_back({s, e.path()});
    std::sort(jobs.begin(), jobs.end(), [](const Job& a, const Job& b) { return a.scen < b.scen; });

    std::ofstream csv(out_csv);
    csv << "set,map,bucket,index,optimal,algo,found,cost,expanded,pushed,los_checks,time_us\n";
    std::mutex mu;
    std::vector<Verify> verify(sets.size());
    std::atomic<size_t> next{0};
    std::atomic<long> done{0};
    const auto t_start = std::chrono::steady_clock::now();
    const std::vector<std::pair<std::string, double>> algos = {
        {"dijkstra", 0.0}, {"astar", 1.0}, {"wastar1.5", 1.5}, {"wastar3", 3.0}, {"jps", 0.0}, {"theta", 0.0}, {"lazy_theta", 0.0}};

    auto worker = [&]() {
        for (size_t j; (j = next++) < jobs.size();) {
            const Job& job = jobs[j];
            const size_t si = std::find(sets.begin(), sets.end(), job.set) - sets.begin();
            const auto scen = mp::load_scenarios(job.scen.string());
            if (scen.empty()) continue;
            const auto grid = mp::Grid::load_movingai((job.scen.parent_path() / scen[0].map).string());
            mp::GridSearch search(grid);
            Verify v;
            std::ostringstream rows;
            rows << std::setprecision(10);
            for (size_t i = 0; i < scen.size(); ++i) {
                const bool timed = every > 0 && i % every == 0;
                if (time_only && !timed) continue;
                const auto& s = scen[i];
                const auto a = search.astar(s.start, s.goal);
                const auto p = search.jps(s.start, s.goal);
                const double ea = a.found ? std::abs(a.cost - s.optimal) : INFINITY;
                const double ej = p.found ? std::abs(p.cost - s.optimal) : INFINITY;
                ++v.scenarios;
                v.astar_max_err = std::max(v.astar_max_err, ea);
                v.jps_max_err = std::max(v.jps_max_err, ej);
                v.astar_bad += ea > TOL;
                v.jps_bad += ej > TOL;
                const bool ok = a.found && p.found && mp::valid_grid_path(grid, a.path) &&
                                mp::valid_grid_path(grid, mp::expand_path(p.path));
                v.invalid += !ok;
                if ((ea > TOL || ej > TOL || !ok) && v.examples.size() < 5) {
                    std::ostringstream ex;
                    ex << s.map << " #" << i << " optimal " << s.optimal << " astar " << a.cost << " jps " << p.cost;
                    v.examples.push_back(ex.str());
                }
                if (!timed) continue;
                for (const auto& [name, w] : algos) {
                    const auto t0 = std::chrono::steady_clock::now();
                    mp::SearchResult r;
                    if (name == "jps") r = search.jps(s.start, s.goal);
                    else if (name == "theta") r = search.theta_star(s.start, s.goal);
                    else if (name == "lazy_theta") r = search.lazy_theta_star(s.start, s.goal);
                    else r = search.astar(s.start, s.goal, w);
                    const double us = 1000.0 * ms_since(t0);
                    rows << job.set << ',' << s.map << ',' << s.bucket << ',' << i << ',' << s.optimal << ',' << name
                         << ',' << r.found << ',' << r.cost << ',' << r.expanded << ',' << r.pushed << ','
                         << (name == "theta" || name == "lazy_theta" ? search.los_checks() : 0) << ',' << us << '\n';
                }
            }
            std::lock_guard<std::mutex> lock(mu);
            csv << rows.str();
            Verify& tot = verify[si];
            tot.scenarios += v.scenarios;
            tot.astar_bad += v.astar_bad;
            tot.jps_bad += v.jps_bad;
            tot.invalid += v.invalid;
            tot.astar_max_err = std::max(tot.astar_max_err, v.astar_max_err);
            tot.jps_max_err = std::max(tot.jps_max_err, v.jps_max_err);
            for (auto& e : v.examples)
                if (tot.examples.size() < 10) tot.examples.push_back(e);
            const long d = ++done;
            if (d % 20 == 0 || d == static_cast<long>(jobs.size()))
                std::cout << d << "/" << jobs.size() << " maps, " << static_cast<int>(ms_since(t_start) / 1000)
                          << " s" << std::endl;
        }
    };
    std::vector<std::thread> pool;
    for (int t = 0; t < threads; ++t) pool.emplace_back(worker);
    for (auto& t : pool) t.join();

    std::ofstream js(out_json);
    js << std::setprecision(10) << "{\n";
    for (size_t i = 0; i < sets.size(); ++i) {
        const Verify& v = verify[i];
        js << "  \"" << sets[i] << "\": {\"scenarios\": " << v.scenarios << ", \"astar_mismatches\": " << v.astar_bad
           << ", \"jps_mismatches\": " << v.jps_bad << ", \"invalid_paths\": " << v.invalid
           << ", \"astar_max_abs_error\": " << v.astar_max_err << ", \"jps_max_abs_error\": " << v.jps_max_err
           << ", \"examples\": [";
        for (size_t e = 0; e < v.examples.size(); ++e) js << (e ? ", " : "") << '"' << v.examples[e] << '"';
        js << "]}" << (i + 1 < sets.size() ? "," : "") << "\n";
    }
    js << "}\n";
    std::cout << "done in " << static_cast<int>(ms_since(t_start) / 1000) << " s\n";
    return 0;
}
