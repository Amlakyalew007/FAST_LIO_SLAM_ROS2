#pragma once

// ============================================
// SC-PGO ROS2 - Timing Utilities
// Ported from: SC-PGO/include/aloam_velodyne/tic_toc.h
// ============================================

#include <ctime>
#include <cstdlib>
#include <chrono>
#include <iostream>  // Added: was missing but used by TicTocV2
#include <string>    // Added: for std::string

// Simple timer class - returns elapsed time in milliseconds
class TicToc
{
public:
    TicToc()
    {
        tic();
    }

    void tic()
    {
        start_ = std::chrono::system_clock::now();
    }

    // Returns elapsed time in milliseconds
    double toc()
    {
        end_ = std::chrono::system_clock::now();
        std::chrono::duration<double> elapsed_seconds = end_ - start_;
        return elapsed_seconds.count() * 1000.0;
    }

private:
    std::chrono::time_point<std::chrono::system_clock> start_, end_;
};

// Timer with optional console output
class TicTocV2
{
public:
    TicTocV2() : disp_(false)
    {
        tic();
    }

    explicit TicTocV2(bool _disp) : disp_(_disp)
    {
        tic();
    }

    void tic()
    {
        start_ = std::chrono::system_clock::now();
    }

    void toc(const std::string& _about_task)
    {
        end_ = std::chrono::system_clock::now();
        std::chrono::duration<double> elapsed_seconds = end_ - start_;
        double elapsed_ms = elapsed_seconds.count() * 1000.0;

        if (disp_)
        {
            std::cout.precision(3);
            std::cout << _about_task << ": " << elapsed_ms << " msec." << std::endl;
        }
    }

    // Added: get elapsed time without printing
    double tocGetTime()
    {
        end_ = std::chrono::system_clock::now();
        std::chrono::duration<double> elapsed_seconds = end_ - start_;
        return elapsed_seconds.count() * 1000.0;
    }

private:
    std::chrono::time_point<std::chrono::system_clock> start_, end_;
    bool disp_;
};