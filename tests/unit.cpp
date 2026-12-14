#include "drive/core.hpp"
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

namespace
{
void test(bool ok, const char* detail)
{
    if (!ok) throw std::runtime_error(detail);
}
}
int main()
{
    try
    {
        static_assert(sizeof(drive::Header)==40, "recording header ABI");
        static_assert(sizeof(drive::Vehicle)==40, "Boreas state ABI");
        test(drive::kind("radar")==drive::Kind::Radar,"topic mapping");
        const char sample[]="123456789";
        test(drive::fingerprint(sample,9)==0xCBF43926U,"CRC32 verification");
        char directory[]="/tmp/drive-unit-XXXXXX";
        test(::mkdtemp(directory)!=nullptr,"temporary directory");
        const auto root=std::string(directory);
        const auto payload=root+"/sensor";
        const auto list=root+"/manifest.tsv";
        {
            std::ofstream(payload) << "123456789";
            std::ofstream(list) << "20 lidar sensor\n10 camera sensor\n";
        }
        auto input=drive::openManifest(list);
        test(input->events()[0].stamp==10 && input->events()[1].size==9,"dataset ordering");
        unsigned char target[9]{};
        input->read(input->events()[1],target);
        test(drive::fingerprint(target,9)==0xCBF43926U,"direct dataset read");
        std::ofstream(list) << "20 lidar ../sensor\n";
        bool rejected=false;
        try { drive::openManifest(list); } catch (const std::runtime_error&) { rejected=true; }
        test(rejected,"manifest path rejection");
        std::remove(payload.c_str()); std::remove(list.c_str()); ::rmdir(root.c_str());
        return 0;
    }
    catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
