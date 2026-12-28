#pragma once

#include <filesystem>
#include <string>
#include <vector>

using namespace std;

namespace coco_person {

constexpr const char* LABELS_URL =
    "https://github.com/ultralytics/assets/releases/download/v0.0.0/coco2017labels.zip";
constexpr const char* IMAGES_URL = "https://s3.amazonaws.com/images.cocodataset.org";
constexpr const char* PERSON_ID = "0";

struct LabelRecord {
    string stem;
    vector<string> rows;
};

struct Args {
    filesystem::path output = "datasets/coco_person";
    int train = 700;
    int test = 200;
    int val = 100;
    unsigned int seed = 42;
};

int run_process(const vector<string>& args);
string run_capture(const vector<string>& args);
void download(const string& url, const filesystem::path& destination);
vector<string> list_label_members(const filesystem::path& zip_path,
                                  const string& source_split);
vector<LabelRecord> take_subset(const filesystem::path& zip_path,
                                vector<string>& members,
                                size_t& cursor,
                                int count,
                                const string& split);
void write_subset(const filesystem::path& root,
                  const string& split,
                  const string& source_split,
                  const vector<LabelRecord>& records);
Args parse_args(int argc, char** argv);

}  // namespace coco_person
