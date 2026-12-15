/*
 * A bottom-up approach for generating particles for the "pf3dTracker" module
 *
 * Copyright (C) 2010 RobotCub Consortium
 *
 * Author: Martim Brandao
 * Note: Should you use or reference my work on your own research, please let me know (mbrandao _AT_ isr.ist.utl.pt)
 *
 * Image sequence as input, N particles (3D position of balls) as output.
 *
 * CopyPolicy: Released under the terms of the GNU GPL v2.0.
 *
 */

#include <yarp/cv/Cv.h>
#include <opencv2/core/version.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#endif
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <iCub/pf3dBottomup.hpp>

#include <iostream>
#include <iomanip>
#include <fstream>
#include <sstream>
#include <ctime>
#include <utility>

//member that is repeatedly called by YARP, to give this object the chance to do something.
//should this function return "false", the object would be terminated.
//I already have one image, when I get here (I either acquire it in the initialization method or in the end of this same method).
bool pf3dBottomup::updateModule()
{
    if(_doneInitializing)
    {
        if (_blur > 0) {
            cv::GaussianBlur(image, image, cv::Size(), _blur, 0, cv::BORDER_REPLICATE);
        }
        cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
        cv::inRange(hsv, cv::Scalar(0, _maskSmin, std::min(_maskVmin, _maskVmax)),
                    cv::Scalar(181, 256, std::max(_maskVmin, _maskVmax)), mask);

        const int channels[] = {0, 1};
        const float hueRange[] = {0, 180};
        const float saturationRange[] = {0, 255};
        const float* ranges[] = {hueRange, saturationRange};
        cv::calcBackProject(&hsv, 1, channels, _object_model.hist, backproject, ranges);
        cv::bitwise_and(backproject, mask, backproject);
        normalize_to_global_max(backproject);

        backproject.convertTo(infloat, CV_32F);
        ss.BuildAll(infloat.ptr<float>());

        scale_space_segmentation(backproject.size(), &ss, backprojectmask2);
        int num_detected_objects = object_localization_simple(
            backprojectmask2(cv::Rect(1, 1, image.cols, image.rows)), &_object_model, &_camera);

        // Output particles
        if(num_detected_objects>0){
            Bottle& particleOutput=_outputParticlePort.prepare(); int count;
            particleOutput.clear();
            particleOutput.addInt32(_nParticles);
            for(count=0;count<_nParticles;count++)
            {
                particleOutput.addFloat64(_object_model.particles.at<float>(0, count));
                particleOutput.addFloat64(_object_model.particles.at<float>(1, count));
                particleOutput.addFloat64(_object_model.particles.at<float>(2, count));
            }
            //particleOutput.addInt32(num_detected_objects);
            _outputParticlePort.write();
        }

        // acquire a new image
        _yarpImage = _inputVideoPort.read(); //read one image from the buffer.
        if (!_yarpImage) {
            return false;
        }
        cv::resize(yarp::cv::toCvMat(*_yarpImage), image, image.size());
        cv::cvtColor(image, image, cv::COLOR_RGB2BGR);
    }    

    return true; //continue. //in this case it means everything is fine.
}


//------------------------------------------------------------------------------------------------------------


//member function that set the object up.
bool pf3dBottomup::configure(ResourceFinder &rf)
{
    _doneInitializing=false;

    string trackedObjectColorTemplate;

    //***********************************
    //Read options from the command line.
    //***********************************
    _inputVideoPortName = rf.check("inputVideoPort",
                Value("/pf3dBottomup/video:i"),
                "Input video port (string)").asString();
    _outputParticlePortName = rf.check("outputParticlePort",
                Value("/pf3dBottomup/particles:o"),
                "Output particle port (string)").asString();

    _inputVideoPort.open(_inputVideoPortName);
    _outputParticlePort.open(_outputParticlePortName);

    _nParticles = rf.check("nParticles",
                Value("100"),
                "Number of particles used in the tracker (int)").asInt32();
    _calibrationImageWidth = rf.check("w",
                Value(640),
                "Image width  (int)").asInt32();
    _calibrationImageHeight = rf.check("h",
                Value(480),
                "Image height (int)").asInt32();
    _camera.fx = rf.check("perspectiveFx",
                Value(1),
                "Focal distance * kx  (double)").asFloat64();
    _camera.fy = rf.check("perspectiveFy",
                Value(1),
                "Focal distance * ky  (double)").asFloat64();
    _camera.cx = rf.check("perspectiveCx",
                Value(1),
                "X position of the projection center, in pixels (double)").asFloat64();
    _camera.cy = rf.check("perspectiveCy",
                Value(1),
                "Y position of the projection center, in pixels (double)").asFloat64();
    _scaleSpaceLevels = rf.check("scaleSpaceLevels",
                Value(3),
                "Number of levels on the scale space (int)").asInt32();
    _maskVmin = rf.check("maskVmin",
                Value(15),
                "Minimum acceptable image value (int)").asInt32();
    _maskVmax = rf.check("maskVmax",
                Value(255),
                "Maximum acceptable image value (int)").asInt32();
    _maskSmin = rf.check("maskSmin",
                Value(70),
                "Minimum acceptable image saturation (int)").asInt32();
    _blur = rf.check("Blur",
                Value(0),
                "Blur variance applied to the input image (int)").asInt32();
    _object_model.raio_esfera = rf.check("sphereRadius",
                Value(0.03),
                "Radius of the sphere in case that is our object (double)").asFloat64();

    trackedObjectColorTemplate = rf.findFile("trackedObjectColorTemplate");
    if(trackedObjectColorTemplate==""){ 
        cout<<"Couldnt find color model specified in pf3dBottomup.ini\n";
        return false;
    }

    // object model
    if (!calc_hist_from_model_2D(trackedObjectColorTemplate, _object_model.hist, _maskVmin, _maskVmax)) {
        return false;
    }
    _object_model.particles.create(3, _nParticles, CV_32FC1);

    // camera model
    _camera.fov = 2*atan(_calibrationImageHeight/(2*_camera.fy))*180/PI; //field of view in degrees
    _camera.aspect = _calibrationImageWidth/(double)_calibrationImageHeight * (_camera.fy/_camera.fx); //aspect ratio
    _camera.znear = 0.01; //Z near
    _camera.zfar = 1000; //Z far

    // scale space
    _scaleSpaceLevels=3;
    _scaleSpaceScales[0]=16.0 * _calibrationImageWidth/640;
    _scaleSpaceScales[1]= 8.0 * _calibrationImageWidth/640;
    _scaleSpaceScales[2]= 4.0 * _calibrationImageWidth/640;
    if (!ss.AllocateResources(_calibrationImageHeight, _calibrationImageWidth, _scaleSpaceLevels,
                              _scaleSpaceScales)) {
        return false;
    }

    // read one image from the stream
    _yarpImage = _inputVideoPort.read();
    if (!_yarpImage) {
        return false;
    }
    const cv::Size imageSize(_calibrationImageWidth, _calibrationImageHeight);
    cv::resize(yarp::cv::toCvMat(*_yarpImage), image, imageSize);
    cv::cvtColor(image, image, cv::COLOR_RGB2BGR);

    // done
    _doneInitializing=true;

    return true;
}


//member that closes the object.
bool pf3dBottomup::close()
{
    // ports
    _inputVideoPort.close();
    _outputParticlePort.close();

    //resources
    ss.FreeResources();
    _object_model.particles.release();
    _object_model.hist.release();
    image.release();
    infloat.release();
    hsv.release();
    mask.release();
    backproject.release();
    backprojectmask2.release();

    return true;
}


//member that closes the object.
bool pf3dBottomup::interruptModule()
{
    //ports
    _inputVideoPort.interrupt();
    _outputParticlePort.interrupt();

    return true;
}


//constructor
pf3dBottomup::pf3dBottomup()
{
}


//destructor
pf3dBottomup::~pf3dBottomup()
{
    cout<<"oh my god! they killed kenny!    you bastards!\n";
}



//------------------------------------------------------------------------------------------------------------
//
//    Segmentation and localization functions
//
//------------------------------------------------------------------------------------------------------------



// Compute the hue/saturation histogram from the color template.
bool pf3dBottomup::calc_hist_from_model_2D(const string& file, cv::Mat& histogram, int vmin, int vmax)
{
    cv::Mat model = cv::imread(file);
    if (model.empty()) {
        return false;
    }

    cv::Mat modelMask;
    cv::cvtColor(model, model, cv::COLOR_BGR2HSV);
    cv::inRange(model, cv::Scalar(0, 70, std::min(vmin, vmax)),
                cv::Scalar(181, 256, std::max(vmin, vmax)), modelMask);

    const int bins[] = {35, 10};
    const int channels[] = {0, 1};
    const float hueRange[] = {0, 180};
    const float saturationRange[] = {0, 255};
    const float* ranges[] = {hueRange, saturationRange};
    cv::Mat counts;
    cv::calcHist(&model, 1, channels, modelMask, counts, 2, bins, ranges);

    // Smooth hue circularly and saturation without wrapping across its endpoints.
    const float kernelFactor = 0.1f;
    histogram = cv::Mat::zeros(bins[0], bins[1], CV_32F);
    for (int h = 0; h < bins[0]; ++h) {
        for (int s = 0; s < bins[1]; ++s) {
            const float count = counts.at<float>(h, s);
            histogram.at<float>(h, s) += (1 + kernelFactor) * count;
            histogram.at<float>((h + bins[0] - 1) % bins[0], s) += kernelFactor * count;
            histogram.at<float>((h + 1) % bins[0], s) += kernelFactor * count;
            for (int step : {-2, -1, 1, 2}) {
                if (s + step >= 0 && s + step < bins[1]) {
                    histogram.at<float>(h, s + step) += kernelFactor * count;
                }
            }
        }
    }

    double maximum;
    cv::minMaxLoc(histogram, nullptr, &maximum);
    if (maximum > 0) {
        histogram.convertTo(histogram, -1, 255.0 / maximum);
    }
    return true;
}

void pf3dBottomup::normalize_to_global_max(cv::Mat& img)
{
    double maximum;
    cv::minMaxLoc(img, nullptr, &maximum);
    const int maxPixel = static_cast<int>(maximum);
    if (maxPixel > 50) {
        for (int row = 0; row < img.rows; ++row) {
            auto* pixels = img.ptr<uchar>(row);
            for (int col = 0; col < img.cols; ++col) {
                pixels[col] = pixels[col] * 255 / maxPixel;
            }
        }
    }
}

void pf3dBottomup::scale_space_segmentation(cv::Size size, ScaleSpace* ss, cv::Mat& result)
{
    const cv::Size maskSize(size.width + 2, size.height + 2);
    result = cv::Mat::zeros(maskSize, CV_8U);
    cv::Mat floodMask(maskSize, CV_8U);
    for (int level = 0; level < ss->GetLevels(); ++level) {
        const cv::Mat values(size, CV_32F, ss->GetLevel(level));
        floodMask.setTo(0);
        floodMask.row(0).setTo(1);
        floodMask.row(maskSize.height - 1).setTo(1);
        floodMask.col(0).setTo(1);
        floodMask.col(maskSize.width - 1).setTo(1);

        for (int row = 1; row < size.height - 1; ++row) {
            for (int col = 1; col < size.width - 1; ++col) {
                const float value = values.at<float>(row, col);
                if (value < 128) {
                    continue;
                }

                bool isMaximum = true;
                for (int dy = -1; dy <= 1 && isMaximum; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        if ((dx != 0 || dy != 0) && value <= values.at<float>(row + dy, col + dx)) {
                            isMaximum = false;
                            break;
                        }
                    }
                }
                if (isMaximum) {
                    adaptiveFloodFill(values, cv::Point(col, row), 80, floodMask);
                }
            }
        }
        cv::bitwise_or(floodMask, result, result);
    }
}

// Guess the 3D position of each segmented ball.
int pf3dBottomup::object_localization_simple(const cv::Mat& segm, ObjectModel* model, CameraModel* camera)
{
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(segm, contours, hierarchy, cv::RETR_CCOMP, cv::CHAIN_APPROX_SIMPLE);

    int count = 0;
    for (int i = contours.empty() ? -1 : 0; i >= 0 && count < _nParticles; i = hierarchy[i][0]) {
        const auto& contour = contours[i];
        const double area = cv::contourArea(contour);
        if (area <= 300.0 * segm.cols / 640) {
            continue;
        }
        const cv::Moments moments = cv::moments(contour);
        const double u = moments.m10 / moments.m00;
        const double v = moments.m01 / moments.m00;
        const double radius = std::sqrt(area / PI);
        const double z = model->raio_esfera / (((u + radius - camera->cx) / camera->fx)
                                                - ((u - camera->cx) / camera->fx));
        model->particles.at<float>(0, count) = z * (u - camera->cx) / camera->fx * 1000;
        model->particles.at<float>(1, count) = z * (v - camera->cy) / camera->fy * 1000;
        model->particles.at<float>(2, count) = z * 1000;
        ++count;
    }

    // Fill the remaining particle slots with scattered versions of the measurements.
    for (int i = 0, j = count; i < count; ++i) {
        for (; j < count + (i + 1) * (_nParticles - count) / count; ++j) {
            model->particles.at<float>(0, j) = model->particles.at<float>(0, i) + SCATTER(30);
            model->particles.at<float>(1, j) = model->particles.at<float>(1, i) + SCATTER(30);
            model->particles.at<float>(2, j) = model->particles.at<float>(2, i) + SCATTER(50);
        }
    }

    return count;
}
