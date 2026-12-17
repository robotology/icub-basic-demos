/**
* Copyright: (C) 2009 RobotCub Consortium
* Authors: Matteo Taiana, Ugo Pattacini
* CopyPolicy: Released under the terms of the GNU GPL v2.0.
*/

#ifndef _PF3DTRACKERSUPPORT_
#define _PF3DTRACKERSUPPORT_

#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

#include <yarp/os/LogStream.h>

#include <opencv2/core.hpp>

struct Lut
{
    int y;
    int u;
    int v;
};

void rgbToYuvBin(int &R, int &G, int &B, int &YBin, int &UBin, int &VBin);


void rgbToYuvBinMatLut(const cv::Mat& image, cv::Mat& yuvBinsImage, Lut *lut);


void fillLut(Lut *lut);

#endif /* _PF3DTRACKERSUPPORT_ */
