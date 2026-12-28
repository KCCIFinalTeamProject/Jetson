// Download a reproducible person-only COCO 2017 subset for Ultralytics YOLO.

#include "Cocomo_Person.h"

#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <mutex>
#include <random>
#include <sstream>
#include <stdexcept>
#include <thread>

using namespace std;
namespace fs = filesystem;

namespace coco_person {
namespace {

bool is_all_digits(const string& s) {
    return !s.empty() && all_of(s.begin(), s.end(), [](unsigned char c) {
        return isdigit(c) != 0;
    });
}

}  // namespace

int run_process(const vector<string>& args) {
    pid_t pid = ::fork();
    if (pid < 0) {
        throw runtime_error("fork() failed");
    }
    if (pid == 0) {
        vector<char*> c_args;
        c_args.reserve(args.size() + 1);
        for (const auto& s : args) {
            c_args.push_back(const_cast<char*>(s.c_str()));
        }
        c_args.push_back(nullptr);
        ::execvp(c_args[0], c_args.data());
        ::_exit(127);
    }
    int status = 0;
    if (::waitpid(pid, &status, 0) < 0) {
        throw runtime_error("waitpid() failed");
    }
    if (WIFEXITED(status)) {
        return WEXITSTATUS(status);
    }
    return 1;
}

string run_capture(const vector<string>& args) {
    int pipefd[2];
    if (::pipe(pipefd) != 0) {
        throw runtime_error("pipe() failed");
    }
    pid_t pid = ::fork();
    if (pid < 0) {
        ::close(pipefd[0]);
        ::close(pipefd[1]);
        throw runtime_error("fork() failed");
    }
    if (pid == 0) {
        ::close(pipefd[0]);
        ::dup2(pipefd[1], STDOUT_FILENO);
        ::close(pipefd[1]);
        vector<char*> c_args;
        c_args.reserve(args.size() + 1);
        for (const auto& s : args) {
            c_args.push_back(const_cast<char*>(s.c_str()));
        }
        c_args.push_back(nullptr);
        ::execvp(c_args[0], c_args.data());
        ::_exit(127);
    }
    ::close(pipefd[1]);
    string out;
    char buf[4096];
    ssize_t n = 0;
    while ((n = ::read(pipefd[0], buf, sizeof(buf))) > 0) {
        out.append(buf, static_cast<size_t>(n));
    }
    ::close(pipefd[0]);
    int status = 0;
    ::waitpid(pid, &status, 0);
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
        throw runtime_error("Command failed: " + args[0]);
    }
    return out;
}

void download(const string& url, const fs::path& destination) {
    if (fs::is_regular_file(destination) && fs::file_size(destination) > 0) {
        return;
    }
    fs::create_directories(destination.parent_path());
    for (int attempt = 0; attempt < 3; ++attempt) {
        fs::path temp_path = destination;
        temp_path += ".tmp." + to_string(attempt) + "." +
                     to_string(hash<thread::id>{}(this_thread::get_id()));
        int rc = run_process({
            "curl", "-fsSL", "--max-time", "30", "-o", temp_path.string(), url
        });
        if (rc == 0 && fs::is_regular_file(temp_path) && fs::file_size(temp_path) > 0) {
            fs::rename(temp_path, destination);
            return;
        }
        error_code ec;
        fs::remove(temp_path, ec);
        if (attempt == 2) {
            throw runtime_error("Download failed: " + url);
        }
        this_thread::sleep_for(chrono::seconds(attempt + 1));
    }
}

vector<string> list_label_members(const fs::path& zip_path, const string& source_split) {
    string listing = run_capture({"unzip", "-Z1", zip_path.string()});
    vector<string> members;
    istringstream iss(listing);
    string line;
    const string suffix_dir = "/labels/" + source_split + "/";
    while (getline(iss, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        fs::path p(line);
        string parent = p.parent_path().string();
        bool matches_dir = (parent == "labels/" + source_split) ||
                           (parent.size() >= suffix_dir.size() - 1 &&
                            line.find("labels/" + source_split + "/") != string::npos &&
                            p.parent_path().filename() == source_split &&
                            p.parent_path().parent_path().filename() == "labels");
        if (matches_dir && p.extension() == ".txt" && is_all_digits(p.stem().string())) {
            members.push_back(line);
        }
    }
    sort(members.begin(), members.end());
    return members;
}

vector<LabelRecord> take_subset(const fs::path& zip_path,
                                vector<string>& members,
                                size_t& cursor,
                                int count,
                                const string& split) {
    int background_remaining = count / 5;
    int positive_remaining = count - background_remaining;
    vector<LabelRecord> subset;
    subset.reserve(static_cast<size_t>(count));

    while (cursor < members.size()) {
        const string& name = members[cursor++];
        string content = run_capture({"unzip", "-p", zip_path.string(), name});
        vector<string> person_rows;
        istringstream iss(content);
        string row;
        while (getline(iss, row)) {
            istringstream riss(row);
            vector<string> fields;
            string f;
            while (riss >> f) {
                fields.push_back(f);
            }
            if (!fields.empty() && fields[0] == PERSON_ID) {
                if (fields.size() != 5) {
                    throw runtime_error("Expected a bounding-box label in " + name);
                }
                person_rows.push_back(fields[0] + " " + fields[1] + " " + fields[2] + " " +
                                      fields[3] + " " + fields[4]);
            }
        }
        if (!person_rows.empty() && positive_remaining > 0) {
            --positive_remaining;
        } else if (person_rows.empty() && background_remaining > 0) {
            --background_remaining;
        } else {
            continue;
        }
        subset.push_back({fs::path(name).stem().string(), move(person_rows)});
        if (static_cast<int>(subset.size()) == count) {
            return subset;
        }
    }
    throw runtime_error("COCO has too few eligible labels left for " + split +
                        " (" + to_string(subset.size()) + "/" +
                        to_string(count) + ").");
}

void write_subset(const fs::path& root,
                  const string& split,
                  const string& source_split,
                  const vector<LabelRecord>& records) {
    fs::path label_dir = root / "labels" / source_split;
    fs::create_directories(label_dir);

    vector<string> rel_paths(records.size());
    atomic<size_t> next_idx{0};
    mutex err_mu;
    string worker_error;

    const unsigned int num_workers = 8;
    vector<thread> workers;
    workers.reserve(num_workers);
    for (unsigned int w = 0; w < num_workers; ++w) {
        workers.emplace_back([&] {
            try {
                while (true) {
                    size_t idx = next_idx.fetch_add(1);
                    if (idx >= records.size()) {
                        break;
                    }
                    const auto& rec = records[idx];
                    string image_file = rec.stem + ".jpg";
                    string relative_image = "images/" + source_split + "/" + image_file;
                    download(string(IMAGES_URL) + "/" + source_split + "/" + image_file,
                             root / relative_image);

                    ofstream lf(label_dir / (rec.stem + ".txt"));
                    for (const auto& row : rec.rows) {
                        lf << row << "\n";
                    }
                    rel_paths[idx] = "./" + relative_image + "\n";
                }
            } catch (const exception& exc) {
                lock_guard<mutex> lock(err_mu);
                if (worker_error.empty()) {
                    worker_error = exc.what();
                }
            }
        });
    }
    for (auto& t : workers) {
        t.join();
    }
    if (!worker_error.empty()) {
        throw runtime_error(worker_error);
    }

    ofstream list_out(root / (split + ".txt"));
    for (const auto& p : rel_paths) {
        list_out << p;
    }
    size_t background = 0;
    for (const auto& r : records) {
        if (r.rows.empty()) {
            ++background;
        }
    }
    cout << split << ": " << records.size() << " images ("
         << (records.size() - background) << " with person labels, "
         << background << " without)" << endl;
}

Args parse_args(int argc, char** argv) {
    Args args;
    auto need_value = [&](int& i, const char* flag) -> string {
        if (i + 1 >= argc) {
            throw runtime_error(string("Missing value for ") + flag);
        }
        return argv[++i];
    };
    for (int i = 1; i < argc; ++i) {
        string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            cout << "usage: " << argv[0]
                 << " [--output DIR] [--train N] [--test N] [--val N] [--seed N]\n";
            exit(0);
        } else if (arg == "--output") {
            args.output = need_value(i, "--output");
        } else if (arg == "--train") {
            args.train = stoi(need_value(i, "--train"));
        } else if (arg == "--test") {
            args.test = stoi(need_value(i, "--test"));
        } else if (arg == "--val") {
            args.val = stoi(need_value(i, "--val"));
        } else if (arg == "--seed") {
            args.seed = static_cast<unsigned int>(stoul(need_value(i, "--seed")));
        } else {
            throw runtime_error("Unknown argument: " + arg);
        }
    }
    if (min({args.train, args.test, args.val}) < 1) {
        throw runtime_error("--train, --val and --test must each be at least 1");
    }
    return args;
}

}  // namespace coco_person

int main(int argc, char** argv) {
    try {
        coco_person::Args args = coco_person::parse_args(argc, argv);
        fs::path root = fs::weakly_canonical(fs::absolute(args.output));
        fs::path labels_zip = root / "coco2017labels.zip";
        cout << "Preparing COCO labels in " << root << endl;
        coco_person::download(coco_person::LABELS_URL, labels_zip);

        mt19937 rng(args.seed);

        auto train_members = coco_person::list_label_members(labels_zip, "train2017");
        shuffle(train_members.begin(), train_members.end(), rng);
        size_t train_cursor = 0;
        auto train = coco_person::take_subset(labels_zip, train_members, train_cursor, args.train, "train");

        auto eval_members = coco_person::list_label_members(labels_zip, "val2017");
        shuffle(eval_members.begin(), eval_members.end(), rng);
        size_t eval_cursor = 0;
        auto val = coco_person::take_subset(labels_zip, eval_members, eval_cursor, args.val, "val");
        auto test = coco_person::take_subset(labels_zip, eval_members, eval_cursor, args.test, "test");

        coco_person::write_subset(root, "train", "train2017", train);
        coco_person::write_subset(root, "val", "val2017", val);
        coco_person::write_subset(root, "test", "val2017", test);

        fs::path config = root / "coco_person.yaml";
        ofstream yaml(config);
        yaml << "path: \"" << root.string() << "\"\n"
             << "train: train.txt\n"
             << "val: val.txt\n"
             << "test: test.txt\n"
             << "names:\n"
             << "  0: person\n";
        cout << "Dataset YAML: " << config << endl;
        return 0;
    } catch (const exception& exc) {
        cerr << exc.what() << "\n";
        return 1;
    }
}
