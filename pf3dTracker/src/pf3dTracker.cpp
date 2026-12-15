/**
*
* Library of the 3d position tracker implementing the particle filter.
* See \ref icub_pf3dtracker \endref
*
* Copyright (C) 2009 RobotCub Consortium
*
* Author: Matteo Taiana
*
* CopyPolicy: Released under the terms of the GNU GPL v2.0.
*
*/

// NOTES:
// distances are trated as in millimeters inside the program, but they are converted to meters when communicating to the outside.
// likelihood is normalized only when communicated to the outside.

// TODO
//
//  0. make things compile and build.
//
//  1. test that the function that computes the histogram from the RGB image works.
//
//  1. check that things behave properly
//
//  2. make sure randomization is really random.
//
//  3. remove stuff that is not used
//
//  4. make the code check the return values (ROBUSTNESS/DEBUGGABILITY).
//
//  5. try to optimize the code, make it faster.
//

//  X. fix the memory leak. DONE

//          il RESAMPLING HA DEI PROBLEMI???: tipicamente la matrice delle particelle e' piena di n-a-n dopo il resampling, se uso poche particelle (non ho provato con molte a vedere come e' l'output).
//          con 5000 particelle sembra che funzioni tutto...

//things to be done:

//1. when the ball is moving towards the camera, the tracker lags behind it... is this because particles that are nearer than the true value to the camera have zero likelihood while the ones that are farther have higher likelihood values? how could i test this? plotting the positions of the particles? how could i solve this?

//2. check the resampling function: sometimes when the image goes blank the tracker programs quits suddenly. it's probably that function trying to write a particle value in an area where it should not (array overflow).

// measure which parts of the tracking loop are using up processing time.

//WISHLIST:
//turn all static arrays into pointers to pointers, so that their size can be chosen at run time (through the configuration file)
//remove unnecessary included headers and namespaces.
//comment the whole project in doxygen style.
//create a pair of support files (.hpp and .cpp) specifically for this project.
//create a variable to contain the parameters for the motion model
//the size of the image is not a parameter.
//there are some functions which have among their parameters "inside_outside_...". this should be fixed, as this value is now defined at compile time.

//DONE:
//fixed: memory leak. when is the memory allocated by OpenCV freed? never? take a look at the small functions I call repeatedly: they might be the cause for the memory leak. use: cvReleaseImage.
//the images are visualized through opencv: change this to the output video port.
//the output data port is not used so far: it should stream the numeric values of the estimates.
//fixed the seg-fault problem. s-f happen when stdDev is high (or at the beginning of a tracking)... seems like a problem in the resampling algorithm.
//fixed. it was a prolem in the randomization that was not really random. 1. check the resampling algorithm: when the acceleration error is low, the tracker starts with particles in 0,0,0 and stays there.
//maybe this is due to the fact that the first images the tracker receives are meaningless, the likelihood is quite low, so the particles are spread a lot and one happens to be near the origin. all the particles are concentrated there and if you don't have a high acceleration noise you get stuck there.
//done. write particles status/likelihood on the particleOutputPort, for visualization purposes.
//   write a client that reads this data and plots particles.

#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <utility>

#include <opencv2/imgcodecs.hpp>

#include <yarp/os/Log.h>
#include <yarp/os/LogStream.h>
#include <yarp/os/ResourceFinder.h>
#include <yarp/cv/Cv.h>

#include <iCub/pf3dTracker.hpp>

using namespace std;
using namespace yarp::os;
using namespace yarp::sig;
using namespace yarp::cv;

void printMat(cv::Mat& A);

//constructor
PF3DTracker::PF3DTracker()
{
}

//destructor
PF3DTracker::~PF3DTracker()
{
}

//member function that set the object up.
bool PF3DTracker::configure(ResourceFinder &rf)
{
    _doneInitializing=false;

    bool failure;
    bool quit;
    string trackedObjectColorTemplate;
    string dataFileName;
    string trackedObjectShapeTemplate;
    string motionModelMatrix;
    string temp;
    int row, column;
    double widthRatio, heightRatio;

    quit=false;
    _saveImagesWithOpencv=false;

    _lut = new Lut[256*256*256];
    //create the look up table lut
    //this shouldn't be done every time
    //TOBEDONE: write the lut on a file and read it back.
    fillLut(_lut);

    srand((unsigned int)time(0)); //make sure random numbers are really random.
    rngState = cv::RNG(rand());

    //allocate some memory and initialize some data structures for colour histograms.
    int dimensions;
    dimensions=3;
    int sizes[3]={YBins,UBins,VBins};
    _modelHistogramMat.create(dimensions, sizes, CV_32FC1);
    if(_modelHistogramMat.empty())
    {
        yWarning("PF3DTracker::open - I wasn\'t able to allocate memory for _modelHistogramMat.");
        quit =true;
    }
    _innerHistogramMat.create(dimensions, sizes, CV_32FC1);
    if(_innerHistogramMat.empty())
    {
        yWarning("PF3DTracker::open - I wasn\'t able to allocate memory for _innerHistogramMat.");
        quit =true;
    }
    _outerHistogramMat.create(dimensions, sizes, CV_32FC1);
    if(_outerHistogramMat.empty())
    {
        yWarning("PF3DTracker::open - I wasn\'t able to allocate memory for _outerHistogramMat.");
        quit =true;
    }

    _model3dPointsMat.create(3, 2*nPixels, CV_32FC1);
    if(_model3dPointsMat.empty())
    {
        yWarning("PF3DTracker::open - I wasn\'t able to allocate memory for _model3dPointsMat.");
        quit =true;
    }
    _points2Mat.create(3, 2*nPixels, CV_32FC1);
    if(_points2Mat.empty())
    {
        yWarning("PF3DTracker::open - I wasn\'t able to allocate memory for _points2Mat.");
        quit =true;
    }
    _tempMat.create(3, 2*nPixels, CV_32FC1);
    if(_tempMat.empty())
    {
        yWarning("PF3DTracker::open - I wasn\'t able to allocate memory for _tempMat.");
        quit =true;
    }

    //***********************************
    //Read options from the command line.
    //***********************************
    string initializationFile = rf.check("from",Value("pf3dTracker.ini"),"Initialization file (string)").asString();
    string context = rf.check("context",Value("pf3dTracker"),"Context (string)").asString();

    /*
    //create and initialize the resource finder
    ResourceFinder rf;
    rf.setDefaultContext(context);
    rf.setDefaultConfigFile(initializationFile);
    rf.configure(0, NULL);
    */

    // pass configuration over to bottle
    Bottle botConfig(rf.toString());
    //botConfig.setMonitor(config.getMonitor()); //is this needed?


    _inputVideoPortName = botConfig.check("inputVideoPort",
                                      Value("/pf3dTracker/video:i"),
                                      "Input video port (string)").asString();
    _inputVideoPort.open(_inputVideoPortName);

    _outputVideoPortName = botConfig.check("outputVideoPort",
                                       Value("/pf3dTracker/video:o"),
                                       "Output video port (string)").asString();
    _outputVideoPort.open(_outputVideoPortName);

    _outputDataPortName = botConfig.check("outputDataPort",
                                      Value("/pf3dTracker/data:o"),
                                      "Output data port (string)").asString();
    _outputDataPort.open(_outputDataPortName);

    _inputParticlePortName = botConfig.check("inputParticlePort",
                                       Value("/pf3dTracker/particles:i"),
                                       "Input particle port (string)").asString();
    _inputParticlePort.open(_inputParticlePortName);

    _outputParticlePortName = botConfig.check("outputParticlePort",
                                       Value("/pf3dTracker/particles:o"),
                                       "Output particle port (string)").asString();
    _outputParticlePort.open(_outputParticlePortName);

    _outputAttentionPortName = botConfig.check("outputAttentionPort",
                                       Value("/pf3dTracker/attention:o"),
                                       "Output attention port (string)").asString();
    _outputAttentionPort.open(_outputAttentionPortName);

    _likelihoodThreshold = (float)botConfig.check("likelihoodThreshold",
                                                  Value(1.0),
                                                  "Likelihood threshold value (double)").asFloat64();

    _attentionOutputMax = botConfig.check("attentionOutputMax",
                                        Value(257),
                                        "attentionOutputMax (double)").asFloat64();
    _attentionOutputDecrease = botConfig.check("attentionOutputDecrease",
                                        Value(0.99),
                                        "attentionOutputDecrease (double)").asFloat64();

    if (botConfig.check("outputUVDataPort"))
    {
        supplyUVdata = true;
        _outputUVDataPortName = botConfig.check("outputUVDataPort",
                                      Value("/PF3DTracker/dataUVOut"),
                                      "Image plane output data port (string)").asString();
        _outputUVDataPort.open(_outputUVDataPortName);
    }
    else 
    {   
        yWarning("No (u,v) data will be supplied");
        supplyUVdata = false;
    }

    _nParticles = botConfig.check("nParticles",
                                    Value("1000"),
                                    "Number of particles used in the tracker (int)").asInt32();

    _colorTransfPolicy = botConfig.check("colorTransfPolicy",
                                    Value("1"),
                                    "Color transformation policy (int)").asInt32();
    if(_colorTransfPolicy!=0 && _colorTransfPolicy!=1)
    {
        yWarning() << "Color trasformation policy "<<_colorTransfPolicy<<" is not yet implemented.";
        quit=true; //stop the execution, after checking all the parameters.
    }

    _inside_outside_difference_weight = (float)botConfig.check("insideOutsideDiffWeight",
                                    Value("1.5"),
                                    "Inside-outside difference weight in the likelihood function (double)").asFloat64();

    _projectionModel = botConfig.check("projectionModel",
                                       Value("perspective"),
                                       "Projection model (string)").asString();

    if(_projectionModel=="perspective")
    {
        bool rfOk=false;
        if (botConfig.check("cameraContext") && botConfig.check("cameraFile") && botConfig.check("cameraGroup"))
        {
            ResourceFinder camera_rf;
            camera_rf.setDefaultContext(botConfig.find("cameraContext").asString().c_str());
            camera_rf.setDefaultConfigFile(botConfig.find("cameraFile").asString().c_str());
            camera_rf.configure(0,NULL);
            Bottle &params=camera_rf.findGroup(botConfig.find("cameraGroup").asString());
            if (!params.isNull())
            {
                _calibrationImageWidth =params.check("w",Value(320)).asInt32();
                _calibrationImageHeight=params.check("h",Value(240)).asInt32();
                _perspectiveFx         =(float)params.check("fx",Value(257.34)).asFloat64();
                _perspectiveFy         =(float)params.check("fy",Value(257.34)).asFloat64();
                _perspectiveCx         =(float)params.check("cx",Value(160.0)).asFloat64();
                _perspectiveCy         =(float)params.check("cy",Value(120.0)).asFloat64();
                rfOk=true;
            }
        }

        if (!rfOk)
        {
            _calibrationImageWidth =botConfig.check("w",Value(320)).asInt32();
            _calibrationImageHeight=botConfig.check("h",Value(240)).asInt32();
            _perspectiveFx         =(float)botConfig.check("perspectiveFx",Value(257.34)).asFloat64();
            _perspectiveFy         =(float)botConfig.check("perspectiveFy",Value(257.34)).asFloat64();
            _perspectiveCx         =(float)botConfig.check("perspectiveCx",Value(160.0)).asFloat64();
            _perspectiveCy         =(float)botConfig.check("perspectiveCy",Value(120.0)).asFloat64();
        }

        cout<<"w ="<<_calibrationImageWidth<<endl;
        cout<<"h ="<<_calibrationImageHeight<<endl;
        cout<<"fx="<<_perspectiveFx<<endl;
        cout<<"fy="<<_perspectiveFy<<endl;
        cout<<"cx="<<_perspectiveCx<<endl;
        cout<<"cy="<<_perspectiveCy<<endl;
    }
    else
    {
        if(_projectionModel=="equidistance" || _projectionModel=="unified")
        {
            yWarning() <<"Projection model "<<_projectionModel<<" is not yet implemented.";
            quit=true; //stop the execution, after checking all the parameters.
        }
        else
        {
            yWarning() <<"The projection model you specified ("<<_projectionModel<<") is not supported.";
            quit=true; //stop the execution, after checking all the parameters.
        }
    }

    _initializationMethod = botConfig.check("initializationMethod",
                                       Value("search"),
                                       "Initialization method (string)").asString();

    if(_initializationMethod=="3dEstimate")
    {
        _initialX = botConfig.check("initialX",
                                    Value("0"),
                                    "Estimated initial X position [m] (double)").asFloat64()*1000; //meters to millimeters
        _initialY = botConfig.check("initialY",
                                    Value("0"),
                                    "Estimated initial Y position [m] (double)").asFloat64()*1000; //meters to millimeters
        _initialZ = botConfig.check("initialZ",
                                    Value("1000"),
                                    "Estimated initial Z position [m] (double)").asFloat64()*1000; //meters to millimeters
    }
    else
    {
        if(_initializationMethod=="2dEstimate" || _initializationMethod=="search")
        {
            yWarning() << "Initialization method "<<_initializationMethod<<" is not yet implemented.";
            quit=true; //stop the execution, after checking all the parameters.
        }
        else
        {
            yWarning() << "The initialization method you specified ("<<_initializationMethod<<") is not supported.";
            quit=true; //stop the execution, after checking all the parameters.
        }
    }

    _trackedObjectType = botConfig.check("trackedObjectType",
                                       Value("sphere"),
                                       "Tracked object type (string)").asString();
    if(_trackedObjectType=="sphere")
    {
        ;//good, this one is implemented.
    //0 means inner and outer circle, 1 means just one circle of the correct size.
    _circleVisualizationMode = botConfig.check("circleVisualizationMode",
                                    Value("0"),
                                    "Visualization mode for the sphere (int)").asInt32();
    }
    else
    {
        if(_trackedObjectType=="parallelogram")
        {
            yWarning() << "Tracked object type "<<_trackedObjectType<<" is not yet implemented.";
            quit=true; //stop the execution, after checking all the parameters.
        }
        else
        {
            yWarning() << "The tracked object type you specified ("<<_trackedObjectType<<") is not supported.";
            quit=true; //stop the execution, after checking all the parameters.
        }
    }

    //*****************************************************
    //Build and read the color model for the tracked object
    //*****************************************************
    //
    trackedObjectColorTemplate = rf.findFile("trackedObjectColorTemplate");
    dataFileName = rf.findFile("trackedObjectTemp");
    //cout<<"$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$"<<trackedObjectColorTemplate<<endl;
  
    failure=computeTemplateHistogram(trackedObjectColorTemplate,dataFileName);
    if(failure)
    {
        yWarning("I had troubles computing the template histogram.");
        quit=true;
    }

    failure=readModelHistogram(_modelHistogramMat,dataFileName.c_str());
    if(failure)
    {
        yWarning("I had troubles reading the template histogram.");
        quit=true;
    }

    //*******************************************
    //Read the shape model for the tracked object
    //*******************************************
    trackedObjectShapeTemplate = rf.findFile("trackedObjectShapeTemplate");
    failure=readInitialmodel3dPoints(_model3dPointsMat,trackedObjectShapeTemplate);
    if(failure)
    {
        yWarning("I had troubles reading the model 3D points.");
        quit=true;
    }

    if((_trackedObjectType=="sphere") && (_circleVisualizationMode==1))
    {
        //create _visualization3dPointsMat and fill it with the average between outer and inner 3D points.
        _visualization3dPointsMat.create( 3, 2*nPixels, CV_32FC1 );
        //only the first half of this matrix is used. the second part can be full of rubbish (not zeros, I guess).
        _visualization3dPointsMat.setTo(1);
        for(row=0;row<3;row++)
        {
            for(column=0;column<nPixels;column++)
            {
                _visualization3dPointsMat.at<float>(row, column)=(_model3dPointsMat.at<float>(row, column)+_model3dPointsMat.at<float>(row, column+nPixels))/2;
            }
        }
    }

    //***************************************************
    //Read the motion model matrix for the tracked object
    //***************************************************

    _accelStDev = (float)botConfig.check("accelStDev",
                                        Value(150.0),
                                        "StDev of acceleration noise (double)").asFloat64();

    motionModelMatrix = rf.findFile("motionModelMatrix");

    //allocate space for the _A matrix. 32bit floats, one channel.
    _A.create(7,7,CV_32FC1);
    failure=readMotionModelMatrix(_A, motionModelMatrix);
    if(failure)
    {
        yWarning("I had troubles reading the motion model matrix.");
        quit=true;
    }

    //allocate memory for the particles;
    _particles.create(7,_nParticles,CV_32FC1);
    //fill the memory with zeros, so that valgrind won't complain.
    _particles.setTo(0);

    //define ways of accessing the particles:
    _particles1 = _particles.row(0);
    _particles2 = _particles.row(1);
    _particles3 = _particles.row(2);
    _particles4 = _particles.row(3);
    _particles5 = _particles.row(4);
    _particles6 = _particles.row(5);
    _particles7 = _particles.row(6);
    _particles1to6 = _particles.rowRange(0, 6);

    //allocate memory for the "new" particles;
    _newParticles.create(7,_nParticles,CV_32FC1);
    _newParticles1to6 = _newParticles.rowRange(0, 6);

    //allocate memory for "noise"
    _noise.create(6,_nParticles,CV_32FC1);
    _noise.setTo(0);
    _noise1 = _noise.rowRange(0, 3);
    _noise1.setTo(0);
    _noise2 = _noise.rowRange(3, 6);
    _noise2.setTo(0);

    //resampling-related stuff.
    _nChildren.create(1,_nParticles,CV_32FC1);
    _label.create(1,_nParticles,CV_32FC1);
    _ramp.create(1,_nParticles,CV_32FC1);
    _u.create(1,_nParticles,CV_32FC1);

    _cumWeight.create(1,_nParticles+1,CV_32FC1);

    int count;
    for(count=0;count<_nParticles;count++)
    {
        _ramp.at<float>(0, count)=(float)count+1.0F;
    }

    temp = botConfig.check("saveImagesWithOpencv",
                                      Value("false"),
                                      "Save elaborated images with OpenCV? (string)").asString();
    if(temp=="true")
    {
        _saveImagesWithOpencv=true;
    }

    if(_saveImagesWithOpencv)
    {
        _saveImagesWithOpencvDir = botConfig.check("saveImagesWithOpencvDir",
                                      Value(""),
                                      "Directory where to save the elaborated images (string)").asString();
    }

    if(_initializationMethod=="3dEstimate")
    {
        //cout<<"Initialization method = 3dEstimate."<<endl;
        //*************************************************************************
        //generate a set of random particles near the estimated initial 3D position
        //*************************************************************************

        float mean,velocityStDev;
        velocityStDev=0; //warning ??? !!! I'm setting parameters for the dynamic model here.

        //initialize X
        mean=(float)_initialX;
        rngState.fill(_particles1, cv::RNG::NORMAL, mean, _accelStDev);
        //initialize Y
        mean=(float)_initialY;
        rngState.fill(_particles2, cv::RNG::NORMAL, mean, _accelStDev);
        //initialize Z
        mean=(float)_initialZ;
        rngState.fill(_particles3, cv::RNG::NORMAL, mean, _accelStDev);
        //initialize VX
        mean=0;
        rngState.fill(_particles4, cv::RNG::NORMAL, mean, velocityStDev);
        //initialize VY
        rngState.fill(_particles5, cv::RNG::NORMAL, mean, velocityStDev);
        //initialize VZ
        rngState.fill(_particles6, cv::RNG::NORMAL, mean, velocityStDev);
    }

    downsampler=0; //this thing is used to send less data to the plotter

    //Matrices-related stuff.
    //connect headers to data, allocate space...
    _rzMat.create(3, 3, CV_32FC1);
    _ryMat.create(3, 3, CV_32FC1);
    _uv.create(2,2*nPixels, CV_32FC1);

    _tempMat1 = _tempMat.row(0);

    _tempMat2 = _tempMat.row(1);

    _tempMat3 = _tempMat.row(2);

    _p2Mat1 = _points2Mat.row(0);
    _p2Mat3 = _points2Mat.row(2);

    _drawingMat.create(3, 2*nPixels, CV_32FC1);
    _projectionMat.create(2, 3, CV_32FC1);


    //testOpenCv(); //Used to test stuff.

    //**********************************
    //Write the header line for the data
    //**********************************
    //cout<<"\033[37;1m"<<"  frame#";
    //cout<<"\033[32;1m"<<"   meanX";
    //cout<<"     meanY";
    //cout<<"     meanZ";
    //cout<<"\033[37;1m   Likelihood";
    //cout<<"  Seing";
    //cout<<"\033[33;1m  meanU";
    //cout<<" meanV";
    //cout<<"\033[37;1m  fps"<<"\033[0m"<<endl;

    cout<<"  frame#";
    cout<<"   meanX";
    cout<<"   meanY";
    cout<<"   meanZ";
    cout<<"   Likelihood";
    cout<<"   Seing";
    cout<<"   meanU";
    cout<<"   meanV";
    cout<<"   fps"<<endl;

    //*********************************************************************
    //Read one image from the stream.
    //*********************************************************************

    _yarpImage = _inputVideoPort.read();
    _inputVideoPort.getEnvelope(_yarpTimestamp);

    if (_yarpImage != NULL)
    {
        widthRatio=(double)_yarpImage->width()/(double)_calibrationImageWidth;
        heightRatio=(double)_yarpImage->height()/(double)_calibrationImageHeight;
        _perspectiveFx=_perspectiveFx*(float)widthRatio;
        _perspectiveFy=_perspectiveFy*(float)heightRatio;
        _perspectiveCx=_perspectiveCx*(float)widthRatio;
        _perspectiveCy=_perspectiveCy*(float)heightRatio;

        _rawImage.create(_yarpImage->height(), _yarpImage->width(), CV_8UC3);
        _transformedImage.create(_yarpImage->height(), _yarpImage->width(), CV_8UC3);
        toCvMat(*_yarpImage).copyTo(_rawImage);

        rgbToYuvBinMatLut(_rawImage,_transformedImage,_lut);

        _framesNotTracking=0;
        _frameCounter=1;
        _attentionOutput=0;

        _lastU=_yarpImage->width()/2.0F;
        _lastV=_yarpImage->height()/2.0F;

        _initialTime=0;
        _finalTime=0;
        _firstFrame=true;
    }

    if(quit==true)
    {
        yWarning("There were problems initializing the object: the execution was interrupted.");
        return false; //there were problems initializing the objet: stop the execution.
    }
    else
    {
        _doneInitializing=true;
        return true;  //the object was set up successfully.
    }
}

//member that closes the object.
bool PF3DTracker::close()
{
    _inputVideoPort.close();
    _outputVideoPort.close();
    _outputDataPort.close();
    _outputUVDataPort.close();
    _inputParticlePort.close();
    _outputParticlePort.close();
    _outputAttentionPort.close();

    _A.release();

    _particles.release();

    _newParticles.release();

    return true;
}

//member that closes the object.
bool PF3DTracker::interruptModule()
{
    _inputVideoPort.interrupt();
    _outputVideoPort.interrupt();
    _outputDataPort.interrupt();
    _outputUVDataPort.interrupt();
    _inputParticlePort.interrupt();
    _outputParticlePort.interrupt();
    _outputAttentionPort.interrupt();

    return true;
}

//member that is repeatedly called by YARP, to give this object the chance to do something.
//should this function return "false", the object would be terminated.
//I already have one image, when I get here (I either acquire it in the initialization method or in the end of this same method).
bool PF3DTracker::updateModule()
{
    if(_doneInitializing)
    {
        int count;
        unsigned int seed;
        float likelihood, mean, maxX, maxY, maxZ;
        float weightedMeanX, weightedMeanY, weightedMeanZ;
        float meanU;
        float meanV;
        float wholeCycle;
        string outputFileName;
        stringstream out;

        seed=rand();

        _finalTime=yarp::os::Time::now();
        wholeCycle=(float)(_finalTime-_initialTime);
        _initialTime=yarp::os::Time::now();

        //*****************************************
        //calculate the likelihood of each particle
        //*****************************************
        float sumLikelihood=0.0;
        float maxLikelihood=0.0;
        int   maxIndex=-1;
        for(count=0;count< _nParticles;count++)
        {
            if(_colorTransfPolicy==0)
            {
                evaluateHypothesisPerspective(_model3dPointsMat,_particles.at<float>(0, count),_particles.at<float>(1, count),_particles.at<float>(2, count),_modelHistogramMat,_transformedImage,_perspectiveFx,_perspectiveFy, _perspectiveCx,_perspectiveCy,_inside_outside_difference_weight,likelihood);
            }
            else
            {
                if(_colorTransfPolicy==1)
                {
                  evaluateHypothesisPerspectiveFromRgbImage(_model3dPointsMat,_particles.at<float>(0, count),_particles.at<float>(1, count),_particles.at<float>(2, count),_modelHistogramMat,_rawImage,_perspectiveFx,_perspectiveFy, _perspectiveCx,_perspectiveCy,_inside_outside_difference_weight,likelihood);
                }
                else
                {
                    yWarning() << "Wrong ID for color transformation policy:"<<_colorTransfPolicy<<". Quitting.";
                    return false;
                }
            }
    
            _particles.at<float>(6, count) = likelihood;
            sumLikelihood+=likelihood;
            if(likelihood>maxLikelihood)
            {
                maxLikelihood=likelihood;
                maxIndex=count;
            }
        }
    
    
        if(maxIndex!=-1)
        {
            maxX=_particles.at<float>(0, maxIndex);
            maxY=_particles.at<float>(1, maxIndex);
            maxZ=_particles.at<float>(2, maxIndex);
        }
        else
        {
            maxX=1;
            maxY=1;
            maxZ=1000;
        }
    
        if(maxLikelihood/exp((float)20.0)>_likelihoodThreshold) //normalizing likelihood
        {
          _seeingObject=1;
          _framesNotTracking=0;
          _attentionOutput=_attentionOutputMax;
        }
        else
        {
          _attentionOutput=_attentionOutput*_attentionOutputDecrease;    
          _seeingObject=0;
          _framesNotTracking+=1;
        }
    
        //******************************************************
        //     //send data to the plotter. COMMENTED FOR EFFICENCY
        //******************************************************
        //     if(downsampler % 3 ==0)
        //     {
        //         //these values might be a mix of the ones before and after the resampling took place. ??? WARNING
        //         Bottle& particleOutput=_outputParticlePort.prepare();
        //         particleOutput.clear();
        //         for(count=0;count<_nParticles;count++)
        //         {
        //             particleOutput.addFloat64((double)(_particles[0][count]));
        //             particleOutput.addFloat64((double)(_particles[1][count]));
        //             particleOutput.addFloat64((double)(_particles[2][count]));
        //             particleOutput.addFloat64((double)(_particles[3][count]));
        //             particleOutput.addFloat64((double)(_particles[4][count]));
        //             particleOutput.addFloat64((double)(_particles[5][count]));
        //             particleOutput.addFloat64((double)(_particles[6][count]));
        //         }
        //         _outputParticlePort.write();
        //     }
        //     downsampler+=1;
    
        //If the likelihood has been under the threshold for 5 frames, reinitialize the tracker.
        //This just works for the sphere.
        if(_framesNotTracking==5 || sumLikelihood==0.0)
        {
            cout<<"**********************************************************************Reset\n";
            float mean,velocityStDev;
            velocityStDev=0; //warning ??? !!! I'm setting parameters for the dynamic model here.
    
            mean=(float)_initialX;
            rngState.fill(_particles1, cv::RNG::NORMAL, mean, _accelStDev);
            //initialize Y
            mean=(float)_initialY;
            rngState.fill(_particles2, cv::RNG::NORMAL, mean, _accelStDev);
            //initialize Z
            mean=(float)_initialZ;
            rngState.fill(_particles3, cv::RNG::NORMAL, mean, _accelStDev);
            //initialize VX
            mean=0;
            rngState.fill(_particles4, cv::RNG::NORMAL, mean, velocityStDev);
            //initialize VY
            rngState.fill(_particles5, cv::RNG::NORMAL, mean, velocityStDev);
            //initialize VZ
            rngState.fill(_particles6, cv::RNG::NORMAL, mean, velocityStDev);

            _framesNotTracking=0;

            weightedMeanX=weightedMeanY=weightedMeanZ=0.0;    // UGO: they should be zeroed before accumulation
            for(count=0;count<_nParticles;count++)
            {
                weightedMeanX+=_particles.at<float>(0, count);
                weightedMeanY+=_particles.at<float>(1, count);
                weightedMeanZ+=_particles.at<float>(2, count);
            }
            weightedMeanX/=_nParticles;
            weightedMeanY/=_nParticles;
            weightedMeanZ/=_nParticles;
            //this mean is not weighted as there is no weight to use: the particles have just been generated.

            //*****************************************
            //WRITE ESTIMATES TO THE SCREEN, FIRST PART
            //*****************************************
            //these are not really estimates, but... 
            cout<<setw(8)<<_frameCounter;
            cout<<setiosflags(ios::fixed)<<setprecision(3)<<setw(8)<<weightedMeanX/1000; //millimeters to meters
            cout<<"  "<<setw(8)<<weightedMeanY/1000; //millimeters to meters
            cout<<"  "<<setiosflags(ios::fixed)<<setprecision(3)<<setw(8)<<weightedMeanZ/1000; //millimeters to meters
            cout<<"  "<<setiosflags(ios::fixed)<<setprecision(5)<<setw(8)<<maxLikelihood/exp((float)20.0); //normalizing likelihood
            cout<<"  "<<setw(5)<<_seeingObject;
        }
        else
        {
            //*********************************************
            //Compute the mean and normalize the likelihood
            //*********************************************
            weightedMeanX=0.0;
            weightedMeanY=0.0;
            weightedMeanZ=0.0;
            for(count=0;count<_nParticles;count++)
            {
                _particles.at<float>(6, count) = (_particles.at<float>(6, count)/sumLikelihood);
                weightedMeanX+=(float)(_particles.at<float>(0, count)*_particles.at<float>(6, count));
                weightedMeanY+=(float)(_particles.at<float>(1, count)*_particles.at<float>(6, count));
                weightedMeanZ+=(float)(_particles.at<float>(2, count)*_particles.at<float>(6, count));
            }

            //*****************************************
            //WRITE ESTIMATES TO THE SCREEN, FIRST PART
            //*****************************************
            //cout<<"\033[37;1m"<<setw(8)<<_frameCounter;
            //cout<<" \033[32;1m"<<setiosflags(ios::fixed)<<setprecision(3)<<setw(8)<<weightedMeanX/1000; //millimeters to meters
            //cout<<"  "<<setw(8)<<weightedMeanY/1000; //millimeters to meters
            //cout<<"  "<<setiosflags(ios::fixed)<<setprecision(3)<<setw(8)<<weightedMeanZ/1000; //millimeters to meters
            //cout<<"  \033[37;1m"<<setiosflags(ios::fixed)<<setprecision(5)<<setw(8)<<maxLikelihood/exp((float)20.0); //normalizing likelihood
            //cout<<"  "<<setw(5)<<_seeingObject;

            cout<<setw(8)<<_frameCounter;
            cout<<setiosflags(ios::fixed)<<setprecision(3)<<setw(8)<<weightedMeanX/1000; //millimeters to meters
            cout<<"  "<<setw(8)<<weightedMeanY/1000; //millimeters to meters
            cout<<"  "<<setiosflags(ios::fixed)<<setprecision(3)<<setw(8)<<weightedMeanZ/1000; //millimeters to meters
            cout<<"  "<<setiosflags(ios::fixed)<<setprecision(5)<<setw(8)<<maxLikelihood/exp((float)20.0); //normalizing likelihood
            cout<<"  "<<setw(5)<<_seeingObject;

            //------------------------------------------------------------martim
            Bottle *particleInput = _inputParticlePort.read(false);
            if (particleInput==NULL)
                _numParticlesReceived=0;
            else
                _numParticlesReceived=(particleInput->get(0)).asInt32();
            if(_numParticlesReceived > _nParticles)
            {
                _numParticlesReceived=0;
                yWarning("PROBLEM: Input particles are more than nParticles.");
            }
            //------------------------------------------------------------end martim

            //**********************
            //RESAMPLE THE PARTICLES
            //**********************
            int minimum_likelihood=10; //do not resample if maximum likelihood is lower than this.
                                     //this is intended to prevent that the particles collapse on the origin when you start the tracker.
            if(maxLikelihood>minimum_likelihood)
            {
                //TODO non funziona ancora, credo: nelle particelle resamplate ci sono dei not-a-number.
                //systematicR(_particles1to6,_particles7,_newParticles);   //SOMETHING'S WRONG HERE: sometimes the new particles look like being messed up ??? !!!
                systematic_resampling(_particles1to6,_particles7,_newParticles,_cumWeight);
            }
            else //I can't apply a resampling with all weights equal to 0!
            {
                //TODO:CHECK that copying the whole thing creates no problems.
                //I think I used to copy only 6 lines to make it faster.
                //ippsCopy_32f(&_particles[0][0], &_newParticles[0][0], 6*_nParticles);
                _particles.copyTo(_newParticles);
            }

            //the "good" particles now are in _newParticles
            //******************************************
            //APPLY THE MOTION MODEL: 1.APPLY THE MATRIX
            //******************************************
            cv::gemm(_A, _newParticles, 1.0, cv::noArray(), 0.0, _particles);

            //the "good" particles now are in _particles
            //********************************************************
            //APPLY THE MOTION MODEL: 2.ADD THE EFFECT OF ACCELERATION
            //********************************************************
            mean = 0; //NEW
            //cout<<"Noise generation parameters: mean= "<<mean<<", accelStDev= "<<_accelStDev<<endl;

            rngState.fill(_noise1, cv::RNG::NORMAL, mean, _accelStDev);


            _noise1.copyTo(_noise2);
            _noise1.convertTo(_noise1, -1, 0.5);//influence on the position is half that on speed.


            
            //cout<<"First element of _particles before addition of noise: "<<_particles.at<float>(0, 0)<<endl;
            cv::add(_particles1to6, _noise,_particles1to6);//sum the influence of the noise to the previous status
            //cout<<"First element of _particles after addition of noise: "<<_particles.at<float>(0, 0)<<endl;

        //------------------------------------------------------------martim
        // get particles from input
        if(_numParticlesReceived > 0){
            int topdownParticles = _nParticles - _numParticlesReceived;
            for(count=0 ; count<_numParticlesReceived ; count++){
                _particles.at<float>(0, topdownParticles+count) = (particleInput->get(1+count*3+0)).asFloat64();
                _particles.at<float>(1, topdownParticles+count) = (particleInput->get(1+count*3+1)).asFloat64();
                _particles.at<float>(2, topdownParticles+count) = (particleInput->get(1+count*3+2)).asFloat64();
                _particles.at<float>(3, topdownParticles+count) = 0;
                _particles.at<float>(4, topdownParticles+count) = 0;
                _particles.at<float>(5, topdownParticles+count) = 0;
                _particles.at<float>(6, topdownParticles+count) = 0.8; //??
            }
            //num_bottomup_objects=(particleInput->get(1+count*3)).asInt32();
        }
        //------------------------------------------------------------end martim
        }

        //************************************
        //DRAW THE SAMPLED POINTS ON THE IMAGE
        //************************************

        if(_circleVisualizationMode==0)
        {
            drawSampledLinesPerspectiveYARP(_model3dPointsMat, weightedMeanX,weightedMeanY,weightedMeanZ, _yarpImage,_perspectiveFx, _perspectiveFy, _perspectiveCx, _perspectiveCy, 255, 255, 255, meanU, meanV);
        }
        if(_circleVisualizationMode==1)
        {
            if(_seeingObject)
                drawContourPerspectiveYARP(_visualization3dPointsMat, weightedMeanX,weightedMeanY,weightedMeanZ, _yarpImage,_perspectiveFx, _perspectiveFy, _perspectiveCx, _perspectiveCy, 0, 255, 0, meanU, meanV);
            else
                drawContourPerspectiveYARP(_visualization3dPointsMat, weightedMeanX,weightedMeanY,weightedMeanZ, _yarpImage,_perspectiveFx, _perspectiveFy, _perspectiveCx, _perspectiveCy, 255,255, 0, meanU, meanV);
        }

        //******************************************
        //WRITE ESTIMATES TO THE SCREEN, SECOND PART
        //******************************************
        //cout<<"\033[33;1m"<<setw(8)<<(int)meanU;
        //cout<<setw(5)<<(int)meanV<<"\033[0m";
        //if(_firstFrame==false)
        //{
        //    cout<<setw(5)<<"\033[37;1m"<<setw(8)<<setiosflags(ios::fixed)<<setprecision(3)<<wholeCycle<<"\033[0m"<<endl;      
        //}
        //else
        //{
        //    cout<<"\033[37;1m   -----\033[0m"<<endl;
        //    _firstFrame=false;
        //}

        cout<<setw(8)<<(int)meanU;
        cout<<setw(5)<<(int)meanV;
        if(_firstFrame==false)
        {
            cout<<setw(5)<<setw(8)<<setiosflags(ios::fixed)<<setprecision(3)<<wholeCycle<<endl;      
        }
        else
        {
            cout<<"   -----"<<endl;
            _firstFrame=false;
        }

        Bottle& output=_outputDataPort.prepare();
        output.clear();
        output.addFloat64(weightedMeanX/1000);//millimeters to meters
        output.addFloat64(weightedMeanY/1000);//millimeters to meters
        output.addFloat64(weightedMeanZ/1000);//millimeters to meters
        output.addFloat64(maxLikelihood/exp((float)20.0));//normalizing likelihood
        output.addFloat64(meanU);
        output.addFloat64(meanV);
        output.addFloat64(_seeingObject);

        //set the envelope for the output port
        _outputDataPort.setEnvelope(_yarpTimestamp);

        _outputDataPort.write();

        if (_seeingObject && supplyUVdata)
        {
            Bottle& outputUV=_outputUVDataPort.prepare();

            outputUV.clear();
            outputUV.addFloat64(meanU);
            outputUV.addFloat64(meanV);

            //set the envelope for the output port
            _outputUVDataPort.setEnvelope(_yarpTimestamp);
            _outputUVDataPort.write();
        }

        Vector& tempVector=_outputAttentionPort.prepare();
        tempVector.resize(5);
        if(maxLikelihood>_likelihoodThreshold)
        {
            tempVector(0) = (meanU-_rawImage.cols/2)/(_rawImage.cols/2)/1.5; //X=(U-width/2) / width
            tempVector(1) = (meanV-_rawImage.rows/2)/(_rawImage.rows/2)/1.5;//Y= -(V-height/2) / height
            //_lastU=meanU; I just keep it to the center of the image, for now.
            //_lastV=meanV;I just keep it to the center of the image, for now.
        }
        else //keep sending the old value, when likelihood is under threshold
        {
            tempVector(0) = ((_lastU-_rawImage.cols/2)/(_rawImage.cols/2)); //X=(U-width/2) / width
            tempVector(1) = ((_lastV-_rawImage.rows/2)/(_rawImage.rows/2));//Y= -(V-height/2) / height
        }

        tempVector(2) = 0;
        tempVector(3) = 0;
        tempVector(4) = _attentionOutput;

        //set the envelope for the output port
        _outputAttentionPort.setEnvelope(_yarpTimestamp);
        _outputAttentionPort.write();

        //************************************
        //Write the elaborated image to a file
        //************************************
        //I should use the output video port, instead.
        //write image to file, openCV.
        if(_saveImagesWithOpencv)
        {
            if(_frameCounter<1000) out << 0;
            if(_frameCounter<100) out << 0;
            if(_frameCounter<10) out << 0;
            out << _frameCounter;
            outputFileName=_saveImagesWithOpencvDir+out.str()+".jpeg";
            toCvMat(*_yarpImage).copyTo(_rawImage);
            cv::imwrite(outputFileName, _rawImage);
        }

        //write the elaborated image on the output port.
        cv::Mat tmpMat=toCvMat(*_yarpImage);
        cv::cvtColor(tmpMat, tmpMat, cv::COLOR_BGR2RGB);
        _outputVideoPort.prepare() = fromCvMat<PixelRgb>(tmpMat);

        //set the envelope for the output port
        _outputVideoPort.setEnvelope(_yarpTimestamp);
        _outputVideoPort.write();

        _frameCounter++;

        //*******************
        //acquire a new image
        //*******************
        _yarpImage = _inputVideoPort.read(); //read one image from the buffer.
        _inputVideoPort.getEnvelope(_yarpTimestamp);

        toCvMat(*_yarpImage).copyTo(_rawImage);

        //*************************************
        //transform the image in the YUV format
        //*************************************
        if(_colorTransfPolicy==0)
        {
            rgbToYuvBinMatLut(_rawImage,_transformedImage,_lut);
        }
        // else do nothing
    }
    //if initialization has not finished, do nothing.

    return true; //continue: in this case it means everything is fine.
}

double PF3DTracker::getPeriod()
{
    return 0.0; // sync with incoming data
}

void PF3DTracker::drawSampledLinesPerspectiveYARP(cv::Mat& model3dPointsMat, float x, float y, float z, ImageOf<PixelRgb> *image,float _perspectiveFx,float  _perspectiveFy ,float _perspectiveCx,float  _perspectiveCy ,int R, int G, int B, float &meanU, float &meanV)
{

    bool failure;
    //cv::Mat uv.create(2,2*nPixels,CV_32FC1);

    //create a copy of the 3D original points.
    model3dPointsMat.copyTo(_drawingMat);

    //****************************
    //ROTOTRANSLATE THE 3D POINTS.
    //****************************
    failure=place3dPointsPerspective(_drawingMat,x,y,z);
    //cout<<"rototraslated points:\n";
    //printMatrix(&model3dPointsDuplicate[0][0],2*nPixels,3);

    //***********************
    //PROJECT 3D POINTS TO 2D
    //***********************
    failure= perspective_projection(_drawingMat, _perspectiveFx, _perspectiveFy, _perspectiveCx, _perspectiveCy, _uv)!=0;
    if(failure)
    {
        yWarning("I had troubles projecting the points.");
    }

    //DRAW    
    int conta,uPosition,vPosition;
    meanU=0;
    meanV=0;
    for(conta=0;conta<nPixels;conta++)
    {
        meanU=meanU+_uv.at<float>(0, conta);
        meanV=meanV+_uv.at<float>(1, conta);

        vPosition= (int)_uv.at<float>(1, conta);
        uPosition= (int)_uv.at<float>(0, conta);
        if((uPosition<_rawImage.cols)&&(uPosition>=0)&&(vPosition<_rawImage.rows)&&(vPosition>=0))
        {
            image->pixel(uPosition,vPosition)= PixelRgb(B,G,R);
        }
        vPosition= (int)_uv.at<float>(1, conta+nPixels);
        uPosition= (int)_uv.at<float>(0, conta+nPixels);
        if((uPosition<_rawImage.cols)&&(uPosition>=0)&&(vPosition<_rawImage.rows)&&(vPosition>=0))
        {
            image->pixel(uPosition,vPosition)= PixelRgb(B,G,R);
        }

    }

    meanU=floor(meanU/nPixels);
    meanV=floor(meanV/nPixels);
    if((meanU<_rawImage.cols)&&(meanU>=0)&&(meanV<_rawImage.rows)&&(meanV>=0))
    {
        image->pixel((int)meanU,(int)meanV)= PixelRgb(B,G,R);
    }

}

void PF3DTracker::drawContourPerspectiveYARP(cv::Mat& model3dPointsMat,float x, float y, float z, ImageOf<PixelRgb> *image,float _perspectiveFx,float  _perspectiveFy ,float _perspectiveCx,float  _perspectiveCy ,int R, int G, int B, float &meanU, float &meanV)
{

    bool failure;
    //cv::Mat uv.create(2,2*nPixels,CV_32FC1);

    //create a copy of the 3D original points.
    model3dPointsMat.copyTo(_drawingMat);

    //****************************
    //ROTOTRANSLATE THE 3D POINTS.
    //****************************
    failure=place3dPointsPerspective(_drawingMat,x,y,z);
    //cout<<"rototraslated points:\n";
    //printMatrix(&model3dPointsDuplicate[0][0],2*nPixels,3);

    //***********************
    //PROJECT 3D POINTS TO 2D
    //***********************
    failure= perspective_projection(_drawingMat, _perspectiveFx, _perspectiveFy, _perspectiveCx, _perspectiveCy, _uv)!=0;
    if(failure)
    {
        yWarning("I had troubles projecting the points.");
    }

    //****
    //Draw
    //****
    int conta,cippa,lippa,uPosition,vPosition;
    meanU=0;
    meanV=0;
    for(conta=0;conta<nPixels;conta++)
    {
        meanV=meanV+_uv.at<float>(1, conta);
        meanU=meanU+_uv.at<float>(0, conta);

        for(lippa=-2;lippa<3;lippa++)
            for(cippa=-2;cippa<3;cippa++)
            {
                vPosition= (int)(_uv.at<float>(1, conta))+lippa-1;
                uPosition= (int)(_uv.at<float>(0, conta))+cippa-1;

                if((uPosition<_rawImage.cols)&&(uPosition>=0)&&(vPosition<_rawImage.rows)&&(vPosition>=0))
                {
                    image->pixel(uPosition,vPosition)= PixelRgb(B,G,R);
                }

            }
    }

    meanU=floor(meanU/nPixels);
    meanV=floor(meanV/nPixels);
    if((meanU<_rawImage.cols)&&(meanU>=0)&&(meanV<_rawImage.rows)&&(meanV>=0))
    {
        image->pixel((int)meanU,(int)meanV)= PixelRgb(B,G,R);
    }

}

bool PF3DTracker::computeTemplateHistogram(string imageFileName,string dataFileName)
{
    int u,v,a,b,c;
    float usedPoints=0;
    //float histogram[YBins][UBins][VBins];
    //float* histogram;
    //histogram = new float[YBins*UBins*VBins]
    int dimensions;
    dimensions=3;
    int sizes[3]={YBins,UBins,VBins};
    //create histogram and allocate memory for it.
    cv::Mat histogram(dimensions, sizes, CV_32FC1);
    if(histogram.empty())
    {
        yWarning("computeTemplateHistogram: I wasn\'t able to allocate memory for histogram.");
        return true; //if I can't do it, I just quit the program.
    }
    //set content of the matrix to zero.
    histogram.setTo(0);
    //load the image
    auto rawImage = cv::imread(imageFileName);
    if( ! rawImage.data) //load the image from file.
    {
        yWarning("I wasn't able to open the image file!");
        return true; //if I can't do it, I just quit the program.
    }
    cv::Mat transformedImage(rawImage.rows, rawImage.cols, CV_8UC3);


    //allocate space for the transformed image

    //transform the image in the YUV format
    rgbToYuvBinMatLut(rawImage,transformedImage,_lut);
    
    //count the frequencies of colour bins, build the histogram.
    for(v=0;v<rawImage.rows;v++)
        for(u=0;u<rawImage.cols;u++)
        {
            //discard white pixels [255,255,255].

            if(!(
                    (((uchar*)(rawImage.data + rawImage.step*v))[u*3+0])==255 && (((uchar*)(rawImage.data + rawImage.step*v))[u*3+1])==255 && (((uchar*)(rawImage.data + rawImage.step*v))[u*3+2])==255)

                )
            {

                a=(((uchar*)(transformedImage.data + transformedImage.step*v))[u*3+0]);//Y bin
                b=(((uchar*)(transformedImage.data + transformedImage.step*v))[u*3+1]);//U bin
                c=(((uchar*)(transformedImage.data + transformedImage.step*v))[u*3+2]);//V bin



                histogram.at<float>(a, b, c) +=1;

                //initial pointer + Y*UBINS*VBINS*histogram->step + U*VBINS*histogram->step + V*histogram->step. RIGHT?
                //histogram[(yuvBinsImage[u][v][0])*UBins*VBins + (yuvBinsImage[u][v][1])*VBins +  (yuvBinsImage[u][v][2]) ]+=1; //increment the correct bin counter.
                usedPoints+=1;
            }
        }

    //normalize
    if(usedPoints>0)  
    {
        //histogram=histogram/usedPoints
        histogram.convertTo(histogram, -1, 1/usedPoints);
    }

    //write the computed histogram to a file.
    ofstream fout(dataFileName.c_str());//open file
    if(!fout)                           //confirm file opened
    {
        yWarning("computeTemplateHistogram: unable to open the csv file to store the histogram.");
        return true;
    }
    else
    {
        for(a=0;a<YBins;a++)
        {
            for(b=0;b<UBins;b++)
            {
                for(c=0;c<VBins;c++)
                {
                    fout<<histogram.at<float>(a, b, c)<<endl;
                }
            }
        }
        fout.close();
    }

    return false;

}

bool PF3DTracker::readModelHistogram(cv::Mat& histogram,const char fileName[])
{
    int c1,c2,c3;
    char line[15];

    ifstream fin(fileName); //open file
    if(!fin)                //confirm file opened
    {
        yWarning("unable to open the csv histogram file.");
        return true;
    }
    else
    {
        for(c1=0;c1<YBins;c1++) 
            for(c2=0;c2<UBins;c2++) 
                for(c3=0;c3<VBins;c3++) 
                {
                    fin.getline(line, 14);
                    histogram.at<float>(c1, c2, c3)=(float)atof(line);
                }   
        return false;
    }
}

bool PF3DTracker::readInitialmodel3dPoints(cv::Mat& points, string fileName)
{
    int c1,c2;
    char line[15];
            
    ifstream fin(fileName.c_str()); //open file
    if(!fin)                        //confirm file opened
    {
        yWarning("unable to open the the 3D model file.");
        return true;
    }
    else
    {
        for(c1=0;c1<3;c1++) 
            for(c2=0;c2<2*nPixels;c2++) 
            {
                fin.getline(line, 14);
                points.at<float>(c1, c2)=(float)atof(line);
            }   
        return false;
    }
}

bool PF3DTracker::readMotionModelMatrix(cv::Mat& points, string fileName)
{
    int c1,c2;
    char line[15];
            
    ifstream fin(fileName.c_str());//open file
    if(!fin)                           //confirm file opened
    {
        yWarning("unable to open the motion model file.");
        return true;
    }
    else
    {
        for(c1=0;c1<7;c1++)
            for(c2=0;c2<7;c2++)
            {
                fin.getline(line, 14);
                points.at<float>(c1, c2) = atof(line);
            }   
        return false;
    }
}

bool PF3DTracker::evaluateHypothesisPerspective(cv::Mat& model3dPointsMat,float x, float y, float z, cv::Mat& modelHistogramMat, cv::Mat& transformedImage,  float fx, float fy, float u0, float v0, float inside_outside, float &likelihood)
{

    bool failure;
    float usedOuterPoints, usedInnerPoints;

    //create a copy of the 3D original points.
    model3dPointsMat.copyTo(_drawingMat);

    //****************************
    //ROTOTRANSLATE THE 3D POINTS.
    //****************************
    failure=place3dPointsPerspective(_drawingMat,x,y,z);

    //***********************
    //PROJECT 3D POINTS TO 2D
    //***********************
    failure= perspective_projection(_drawingMat, _perspectiveFx, _perspectiveFy, _perspectiveCx, _perspectiveCy, _uv)!=0;
    if(failure)
    {
        yWarning("I had troubles projecting the points.");
    }

    computeHistogram(_uv, transformedImage,  _innerHistogramMat, usedInnerPoints, _outerHistogramMat, usedOuterPoints);
    //if((usedInnerPoints<nPixels)||(usedOuterPoints<nPixels))
    //    likelihood=0;
    //else
    failure=calculateLikelihood(_modelHistogramMat, _innerHistogramMat,_outerHistogramMat, inside_outside,likelihood);

    likelihood=exp(20*likelihood); //no need to divide: I'm normalizing later.

    //make hypotheses with pixels outside the image less likely.
    likelihood=likelihood*((float)usedInnerPoints/nPixels)*((float)usedInnerPoints/nPixels)*((float)usedOuterPoints/nPixels)*((float)usedOuterPoints/nPixels);

    return false;
}

bool PF3DTracker::evaluateHypothesisPerspectiveFromRgbImage(cv::Mat& model3dPointsMat,float x, float y, float z, cv::Mat& modelHistogramMat, cv::Mat& image,  float fx, float fy, float u0, float v0, float inside_outside, float &likelihood)
{
//TODO

    bool failure;
    float usedOuterPoints, usedInnerPoints;

    //create a copy of the 3D original points.
    model3dPointsMat.copyTo(_drawingMat);

    //****************************
    //ROTOTRANSLATE THE 3D POINTS.
    //****************************
    failure=place3dPointsPerspective(_drawingMat,x,y,z);

    //***********************
    //PROJECT 3D POINTS TO 2D
    //***********************
    failure= perspective_projection(_drawingMat, _perspectiveFx, _perspectiveFy, _perspectiveCx, _perspectiveCy, _uv)!=0;
    if(failure)
    {
        yWarning("I had troubles projecting the points.");
    }

    computeHistogramFromRgbImage(_uv, image,  _innerHistogramMat, usedInnerPoints, _outerHistogramMat, usedOuterPoints);
    //if((usedInnerPoints<nPixels)||(usedOuterPoints<nPixels))
    //    likelihood=0;
    //else
    failure=calculateLikelihood(_modelHistogramMat, _innerHistogramMat, _outerHistogramMat, inside_outside,likelihood);
    
    likelihood=exp(20*likelihood); //no need to divide: I'm normalizing later.
    
    //make hypotheses with pixels outside the image less likely.
    likelihood=likelihood*((float)usedInnerPoints/nPixels)*((float)usedInnerPoints/nPixels)*((float)usedOuterPoints/nPixels)*((float)usedOuterPoints/nPixels);
    
    return false;
}

bool PF3DTracker::systematic_resampling(cv::Mat& oldParticlesState, cv::Mat& oldParticlesWeights, cv::Mat& newParticlesState, cv::Mat& cumWeight)
{
    //function [newParticlesState] = systematic_resampling(oldParticlesWeight, oldParticlesState)

    double u; //random number [0,1)
    double sum;
    int c1;
    int rIndex;  //index of the randomized array
    int cIndex;  //index of the cumulative weight array. cIndex -1 indicates which particle we think of resampling.
    int npIndex; //%new particle index, tells me how many particles have been created so far.
    int numParticlesToGenerate = _nParticles - _numParticlesReceived; //martim

    //%N is the number of particles.
    //[lines, N] = size(oldParticlesWeight);
    //in CPP, _nParticles is the number of particles.

    //%NORMALIZE THE WEIGHTS, so that sum(oldParticles)=1.
    //oldParticlesWeight = oldParticlesWeight / sum(oldParticlesWeight);
    sum=0;
    for(c1=0;c1<_nParticles;c1++)
    {
        sum+=oldParticlesWeights.at<float>(0, c1);
    }
    for(c1=0;c1<_nParticles;c1++)
    {
        oldParticlesWeights.at<float>(0, c1) = (oldParticlesWeights.at<float>(0, c1))/(float)sum;
    }

    //%GENERATE N RANDOM VALUES
    //u = rand(1)/N; %random value [0,1/N)
    u=1/(double)numParticlesToGenerate*((double)rand()/(double)RAND_MAX); //martim

    //%the randomized values are going to be u, u+1/N, u+2/N, etc.
    //%instread of accessing this vector, the elements are computed on the fly:
    //%randomVector(a)= (a-1)/N+u.

    //%COMPUTE THE ARRAY OF CUMULATIVE WEIGHTS
    //cumWeight=zeros(1,N+1);
    //cumWeight[0]=0;
    cumWeight.at<float>(0, 0)=0;
    for(c1=0;c1<_nParticles;c1++)
    {
        //cumWeight[c1+1]=cumWeight[c1]+oldParticlesWeight[c1];

        cumWeight.at<float>(0, c1+1)=cumWeight.at<float>(0, c1)+oldParticlesWeights.at<float>(0, c1);
        //cout<<"cumulative at position "<<c1+1<<" = "<<cumWeight.at<float>(0, c1+1)<<endl;

    }
    //CHECK IF THERE IS SOME ROUNDING ERROR IN THE END OF THE ARRAY.
    //if(cumWeight[_nParticles]!=1)
    if(cumWeight.at<float>(0, _nParticles)!=1)
    {
        //fprintf('rounding error?\n');
        //printf("cumWeight[_nParticles]==%15.10e\n",cumWeight.at<float>(0, _nParticles));
        cumWeight.at<float>(0, _nParticles)=1;
        if( cumWeight.at<float>(0, _nParticles)!=1)
        {
            //printf("still different\n");
        }
        else
        {
            //printf("now it-s ok\n");
        }
    }

    //cout<<"cumulative at position "<<_nParticles-1<<" = "<<cumWeight.at<float>(0, _nParticles-1)<<endl;
    //cout<<"cumulative at position "<<_nParticles<<" = "<<cumWeight.at<float>(0, _nParticles)<<endl;

    //%PERFORM THE ACTUAL RESAMPLING
    rIndex=0; //index of the randomized array
    cIndex=1; //index of the cumulative weight array. cIndex -1 indicates which particle we think of resampling.
    npIndex=0; //new particle index, tells me how many particles have been created so far.

    while(npIndex < numParticlesToGenerate) //martim
    {
        //siamo sicuri che deve essere >=? ??? !!! WARNING
        if(cumWeight.at<float>(0, cIndex)>=(double)rIndex/(double)numParticlesToGenerate+u) //martim
        {
            //%particle cIndex-1 should be copied.
            //printf("replicating particle %d\n",cIndex-1);
            //newParticlesState(npIndex)=oldParticlesState(cIndex-1);
            newParticlesState.at<float>(0, npIndex)=oldParticlesState.at<float>(0, cIndex-1);
            newParticlesState.at<float>(1, npIndex)=oldParticlesState.at<float>(1, cIndex-1);
            newParticlesState.at<float>(2, npIndex)=oldParticlesState.at<float>(2, cIndex-1);
            newParticlesState.at<float>(3, npIndex)=oldParticlesState.at<float>(3, cIndex-1);
            newParticlesState.at<float>(4, npIndex)=oldParticlesState.at<float>(4, cIndex-1);
            newParticlesState.at<float>(5, npIndex)=oldParticlesState.at<float>(5, cIndex-1);
            newParticlesState.at<float>(6, npIndex)=0; //initializing weight
            rIndex=rIndex+1;
            npIndex=npIndex+1;
        }
        else
        {
            //printf("not replicating particle %d\n",cIndex-1);
            cIndex=cIndex+1;
        }
    }

    return false;
}

bool PF3DTracker::systematicR(cv::Mat& inState, cv::Mat& weights, cv::Mat& outState)
{
    float N=(float)_nParticles;
    float s=1.0F/N;

    _nChildren.setTo(0);

    _ramp.copyTo(_label); //label should be like: 1,2,3,4,5,6...

    float auxw=0;
    int li=0; //label of the current point

    //initialization
    float T;
    T=s*((float)rand()/(float)RAND_MAX); //random number between 0 and s.

    int j=1;
    float Q=0;
    int i=0;

    rngState.fill(_u, cv::RNG::UNIFORM, 0, 1);

    while((T<1)  && (i<_nParticles)) //the second part of the condition is a hack:
                                     // the loop sometimes doesn't stop without it.
    {
        if((Q>T) && (i<_nParticles))//the second part of the condition is a hack:
                                    // the loop sometimes doesn't stop without it.
        {
            T=T+s;

            _nChildren.at<float>(0, li-1)+=1;
        }
        else //the first time it passes by here.
        {
            i=(int)(floor((N-j+1)*(_u.at<float>(0, j-1)))+j); //De Freitas uses "fix" in matlab... I guess floor should do, in this case. MAYBE NOT?

            auxw=weights.at<float>(0, i-1);

            li=(int)_label.at<float>(0, i-1); //C'E' QUALCOSA CHE NON VA QUI.
            Q=Q+auxw;

            weights.at<float>(0, i-1)=weights.at<float>(0, j-1);
            _label.at<float>(0, i-1) = _label.at<float>(0, j-1);
            j=j+1;
        }
    }

    //COPY STUFF. I SHOULD COPY THE STATE OF THE PARTICLES, HERE.
    int index=1;
    for(i=0;i<N;i++)
    {
        if(_nChildren.at<float>(0, i)>0)
        {
            for(j=index;(j<index+_nChildren.at<float>(0, i))&&(j<_nParticles+1);j++)  //WARNING: ??? !!! I MIGHT WELL HAVE MESSED SOMETHING UP HERE.
            {   
                outState.at<float>(0, j-1)=inState.at<float>(0, i);
                outState.at<float>(1, j-1)=inState.at<float>(1, i);
                outState.at<float>(2, j-1)=inState.at<float>(2, i);
                outState.at<float>(3, j-1)=inState.at<float>(3, i);
                outState.at<float>(4, j-1)=inState.at<float>(4, i);
                outState.at<float>(5, j-1)=inState.at<float>(5, i);
            }
        }
        index=index+(int)_nChildren.at<float>(0, i);
    }

    return false;
}

bool PF3DTracker::place3dPointsPerspective(cv::Mat& points, float x, float y, float z)
{
    //*********************
    // 0. Prepare some data
    //*********************
    float floorDistance=sqrt(x*x+y*y);      //horizontal distance from the optical center to the ball
    float distance=sqrt(x*x+y*y+z*z);       //distance from the optical center to the ball

    float cosAlpha=floorDistance/distance;  //cosine of an angle needed for a rotation
    float sinAlpha=-z/distance;             //sine of an angle needed for a rotation
    float cosBeta=x/floorDistance;          //cosine of an angle needed for a rotation
    float sinBeta=y/floorDistance;          //sine of an angle needed for a rotation

    //Rotation matrix Rz: [3 x 3]
    _rzMat.at<float>(0, 0)=  cosBeta;
    _rzMat.at<float>(0, 1)= -sinBeta;
    _rzMat.at<float>(0, 2)=        0;
    _rzMat.at<float>(1, 0)=  sinBeta;
    _rzMat.at<float>(1, 1)=  cosBeta;
    _rzMat.at<float>(1, 2)=        0;
    _rzMat.at<float>(2, 0)=        0;
    _rzMat.at<float>(2, 1)=        0;
    _rzMat.at<float>(2, 2)=        1;

    //Rotation matrix Ry: [3 x 3]
    _ryMat.at<float>(0, 0)=  cosAlpha;
    _ryMat.at<float>(0, 1)=         0;
    _ryMat.at<float>(0, 2)=  sinAlpha;
    _ryMat.at<float>(1, 0)=         0;
    _ryMat.at<float>(1, 1)=         1;
    _ryMat.at<float>(1, 2)=         0;
    _ryMat.at<float>(2, 0)= -sinAlpha;
    _ryMat.at<float>(2, 1)=         0;
    _ryMat.at<float>(2, 2)=  cosAlpha;

    //***********************************
    // 1. Rotate points around the Y axis
    //***********************************
    //Multiply Ry by points
    //_points2Mat=_ryMat*points     [3 x 2*nPixels]
    cv::gemm(_ryMat, points, 1.0, cv::noArray(), 0.0, _points2Mat);

    //*****************************************
    // 2. Apply a vertical and horizontal shift
    //*****************************************
    //sum floorDistance to all the elements in the first row of "points2".
    _tempMat1.setTo(floorDistance);
    cv::add(_p2Mat1, _tempMat1,_p2Mat1);         //_p2Mat1=_p2Mat1+_tempMat1.

    //sum z to the third row of "points2".
    _tempMat3.setTo(z);
    cv::add(_p2Mat3, _tempMat3,_p2Mat3);         //_p2Mat3=_p2Mat3+_tempMat3.

    //**********************************
    //3. Rotate points around the Z axis
    //**********************************
    //Multiply RZ by "points2", put the result in "points"
    //points=_rzMat*_points2Mat     [3 x 2*nPixels]
    cv::gemm(_rzMat, _points2Mat, 1.0, cv::noArray(), 0.0, points);

    return false;
}


int PF3DTracker::perspective_projection(cv::Mat& xyz, float fx, float fy, float cx, float cy, cv::Mat& uv)
{
    //fill the projection matrix with the current values.
    _projectionMat.at<float>(0, 0)= fx;
    _projectionMat.at<float>(0, 1)=  0;
    _projectionMat.at<float>(0, 2)= cx;
    _projectionMat.at<float>(1, 0)=  0;
    _projectionMat.at<float>(1, 1)= fy;
    _projectionMat.at<float>(1, 2)= cy;

//     int a,b;
//     for(a=0;a<2;a++)
//     {
//         cout<<"LINE ";
//         for(b=0;b<3;b++)
//         {
//             cout<<_projectionMat.at<float>(a, b)<<",";
//         }
//         cout<<"\n";
//     }
//     cout<<"\n";

//     for(a=0;a<3;a++)
//     {
//         cout<<"LINE ";
//         for(b=0;b<2*nPixels;b++)
//         {
//             cout<<xyz.at<float>(a, b)<<",";
//         }
//         cout<<"\n";
//     }
//     cout<<"\n";

    //#####################################################
    //For every column of XYZ, divide each element by Z(i).
    //#####################################################
    //setup

    _xyzMat1 = xyz.row(0);
    _xyzMat2 = xyz.row(1);
    _xyzMat3 = xyz.row(2);

    //divide X (the first line of xyz) by Z (the third line of xyz).
    cv::divide(_xyzMat1, _xyzMat3, _xyzMat1, 1 );

//     for(a=0;a<3;a++)
//     {
//         cout<<"LINE ";
//         for(b=0;b<2*nPixels;b++)
//         {
//             cout<<xyz.at<float>(a, b)<<",";
//         }
//         cout<<"\n";
//     }
//     cout<<"\n";

    //divide Y (the second line of xyz) by Z (the third line of xyz).
    cv::divide(_xyzMat2, _xyzMat3, _xyzMat2, 1 );

//     for(a=0;a<3;a++)
//     {
//         cout<<"LINE ";
//         for(b=0;b<2*nPixels;b++)
//         {
//             cout<<xyz.at<float>(a, b)<<",";
//         }
//         cout<<"\n";
//     }
//     cout<<"\n";

    //set all elements of Z to 1.
    _xyzMat3.setTo(1);

//     for(a=0;a<3;a++)
//     {
//         cout<<"LINE ";
//         for(b=0;b<2*nPixels;b++)
//         {
//             cout<<xyz.at<float>(a, b)<<",";
//         }
//         cout<<"\n";
//     }
//     cout<<"\n";

    //#########################
    //UV=projectionMat*(XYZ/Z).
    //#########################
    cv::gemm(_projectionMat, xyz, 1.0, cv::noArray(), 0.0, uv);

/*    for(a=0;a<2;a++)
    {
        cout<<"LINE ";
        for(b=0;b<2*nPixels;b++)
        {
            cout<<_uv.at<float>(a, b)<<",";
        }
        cout<<"\n";
    }
    cout<<"\n";*/
    return 0;
    
}        

bool PF3DTracker::computeHistogram(cv::Mat& uv, cv::Mat& transformedImage,  cv::Mat& innerHistogramMat, float &usedInnerPoints, cv::Mat& outerHistogramMat, float &usedOuterPoints)
{
    int count;
    int u, v, a, b, c;

    usedInnerPoints=0;
    innerHistogramMat.setTo(0);
    
    for(count=0;count<nPixels;count++)
    {
        u=(int)uv.at<float>(0, count); //truncating ??? !!! warning
        v=(int)uv.at<float>(1, count); //truncating ??? !!! warning
        if((v<transformedImage.rows)&&(v>=0)&&(u<transformedImage.cols)&&(u>=0))
        {
            a=transformedImage.at<cv::Vec3b>(v, u)[0];//Y bin
            b=transformedImage.at<cv::Vec3b>(v, u)[1];//U bin
            c=transformedImage.at<cv::Vec3b>(v, u)[2];//V bin
            innerHistogramMat.at<float>(a, b, c) +=1;
            usedInnerPoints+=1;
        }
    }

    if(usedInnerPoints>0)
    {
        innerHistogramMat.convertTo(innerHistogramMat, -1, 1/usedInnerPoints);
    }

    usedOuterPoints=0;
    outerHistogramMat.setTo(0);
    for(count=nPixels;count<2*nPixels;count++)
    {
        u=(int)uv.at<float>(0, count); //truncating ??? !!! warning
        v=(int)uv.at<float>(1, count); //truncating ??? !!! warning
        if((v<transformedImage.rows)&&(v>=0)&&(u<transformedImage.cols)&&(u>=0))
        {
            a=transformedImage.at<cv::Vec3b>(v, u)[0];//Y bin
            b=transformedImage.at<cv::Vec3b>(v, u)[1];//U bin
            c=transformedImage.at<cv::Vec3b>(v, u)[2];//V bin
            outerHistogramMat.at<float>(a, b, c) +=1;
            usedOuterPoints+=1;
        }
    }
    if(usedOuterPoints>0)
    {
        outerHistogramMat.convertTo(outerHistogramMat, -1, 1/usedOuterPoints);
    }

    return false;
}

bool PF3DTracker::computeHistogramFromRgbImage(cv::Mat& uv, cv::Mat& image,  cv::Mat& innerHistogramMat, float &usedInnerPoints, cv::Mat& outerHistogramMat, float &usedOuterPoints)
{
    int count;
    int u,v;
    int r,g,b;
    int index;

    ////////
    //INNER/
    ////////
    usedInnerPoints=0;
    innerHistogramMat.setTo(0);
    for(count=0;count<nPixels;count++)
    {
        u=(int)uv.at<float>(0, count); //truncating ??? !!! warning
        v=(int)uv.at<float>(1, count); //truncating ??? !!! warning
        if((v<image.rows)&&(v>=0)&&(u<image.cols)&&(u>=0))
        {
            //transform the color from RGB to HSI bin.
            r=image.at<cv::Vec3b>(v, u)[0];
            g=image.at<cv::Vec3b>(v, u)[1];
            b=image.at<cv::Vec3b>(v, u)[2];
            index=r*65536+g*256+b;
            //increase the bin counter
            innerHistogramMat.at<float>(_lut[index].y, _lut[index].u, _lut[index].v) +=1;
            usedInnerPoints+=1;
        }
    }

    //cout<<"inner points="<<usedInnerPoints<<endl;
    if(usedInnerPoints>0)
    {
        innerHistogramMat.convertTo(innerHistogramMat, -1, 1/usedInnerPoints);
    }

    ////////
    //OUTER/
    ////////
    usedOuterPoints=0;
    outerHistogramMat.setTo(0);
    for(count=nPixels;count<2*nPixels;count++)
    {
        u=(int)uv.at<float>(0, count); //truncating ??? !!! warning
        v=(int)uv.at<float>(1, count); //truncating ??? !!! warning
        if((v<image.rows)&&(v>=0)&&(u<image.cols)&&(u>=0))
        {
            //transform the color from RGB to HSI bin.
            r=image.at<cv::Vec3b>(v, u)[0];
            g=image.at<cv::Vec3b>(v, u)[1];
            b=image.at<cv::Vec3b>(v, u)[2];
            index=r*65536+g*256+b;
            //increase the bin counter
            outerHistogramMat.at<float>(_lut[index].y, _lut[index].u, _lut[index].v) +=1;
            usedOuterPoints+=1;
        }
    }
    if(usedOuterPoints>0)
    {
        outerHistogramMat.convertTo(outerHistogramMat, -1, 1/usedOuterPoints);
    }

    return false;
}

bool PF3DTracker::calculateLikelihood(cv::Mat& templateHistogramMat, cv::Mat& innerHistogramMat, cv::Mat& outerHistogramMat, float inside_outside, float &likelihood)
{
    likelihood=0;
    int a,b,c;
    for(a=0;a<YBins;a++)
        for(b=0;b<UBins;b++)
            for(c=0;c<VBins;c++)
            {
                likelihood=likelihood + sqrt( 
                innerHistogramMat.at<float>(a, b, c) *
                templateHistogramMat.at<float>(a, b, c))
                - _inside_outside_difference_weight*sqrt(
                outerHistogramMat.at<float>(a, b, c) *
                innerHistogramMat.at<float>(a, b, c));

             }
    likelihood=(likelihood+_inside_outside_difference_weight)/(1+_inside_outside_difference_weight);
    if(likelihood<0)
        yWarning("LIKELIHOOD<0!!!");
    return false;
}

bool PF3DTracker::testOpenCv()
{
    int type;
    bool failure;
    type=CV_32FC1; //32 bits, signed, one channel.
    cv::Mat points;

    points.create( 3, 2*nPixels, type );
    readInitialmodel3dPoints(points, "models/initial_ball_points_46mm_30percent.csv");

    failure = place3dPointsPerspective(points,100,200,1000); //Funziona...

    failure = perspective_projection(points, _perspectiveFx, _perspectiveFy, _perspectiveCx, _perspectiveCy, _uv)!=0;

    return true;

}

void printMat(cv::Mat& A)
{
    int a,b;
    for(a=0;a<A.rows;a++)
    {
        for(b=0;b<A.cols;b++)
        {
            cout<<A.at<float>(a, b)<<",";
        }
        cout<<"\n";
    }
}
