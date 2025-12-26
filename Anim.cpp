#include <opencv2/opencv.hpp>
#include <cmath>
#include "Anim.h"
#include "Robot.h"

static int WIDTH, HEIGHT;
static int mouseX, mouseY;
static bool mouseClicked = false;

static WorkSpace workspace;
static cv::Mat canvas;

float animationDuration = 1.0f; // saniye
int totalSamples = 10000;
float fps = 60.0f;
float totalFrames = animationDuration * fps; // 300 frame
float samplesPerFrame = totalSamples / totalFrames;
static bool animFinished = false;
static float final_t1, final_t2, final_t3;

void mouse_callback(int event, int x, int y, int, void*)
{
    if (event == cv::EVENT_LBUTTONUP) {
        mouseX = x - WIDTH / 2;
        mouseY = -(y - HEIGHT);
        mouseClicked = true;
        cout << mouseY << endl;
    }
}

static cv::Mat bgImage;

void AnimInit()
{
    bgImage = cv::imread("C:/Users/Hypno/OneDrive/Masaüstü/kingDice.jpg");
    WIDTH = workspace.windowSizeX;
    HEIGHT = workspace.windowSizeY;
    cv::resize(bgImage, bgImage, cv::Size(WIDTH, HEIGHT));

    canvas = cv::Mat::zeros(cv::Size(WIDTH, HEIGHT), CV_8UC3);
    if (WIDTH <= 0 || HEIGHT <= 0) {
        throw std::runtime_error("Invalid window size");
    }
    cv::namedWindow("HypnoRobo");
    cv::setMouseCallback("HypnoRobo", mouse_callback);
}


AnimEvent AnimFrame(Angles& angles)
{
    static Point2d lockedStart;
    static bool hasPath = false;
    AnimEvent ev;
    static std::vector<Point2d> path;
    //canvas = cv::Scalar(50, 50, 50);
    bgImage.copyTo(canvas);

    Point2d point1, point2, point3;
    if (animPlaying) {
        int idx = static_cast<int>(animIndex);

        if (idx >= totalSamples) {
            animPlaying = false;
            idx = totalSamples - 1;
            final_t1 = h_t1[idx];
            final_t2 = h_t2[idx];
            final_t3 = h_t3[idx];

            animFinished = true;
        }

        angles.t1rad = h_t1[idx];
        angles.t2rad = h_t2[idx];
        angles.t3rad = h_t3[idx];

        animIndex += samplesPerFrame;
    }
    if (!animPlaying && animFinished) {
        angles.t1rad = final_t1;
        angles.t2rad = final_t2;
        angles.t3rad = final_t3;
    }

    point1 = workspace.calculateFKPoint(1, point1, L1, 0, 0, angles);
    point2 = workspace.calculateFKPoint(2, point2, L1, L2, 0, angles);
    point3 = workspace.calculateFKPoint(3, point3, L1, L2, L3, angles);

    int CENTER_X = WIDTH / 2;

    cv::Point p1_start(CENTER_X, HEIGHT);
    cv::Point p1_end(CENTER_X + point1.x, HEIGHT - point1.y);
    cv::Point p2_end(CENTER_X + point2.x, HEIGHT - point2.y);
    cv::Point p3_end(CENTER_X + point3.x, HEIGHT - point3.y);

    // Engel þu an yok ama olursa
    //cv::circle(canvas, { 600, 200 }, 30, { 0,0,255 }, -1);
    // 
    

    cv::circle(canvas, { CENTER_X, HEIGHT }, L1 + L2 + L3, { 224,245,201 }, -1);

    // Robot
    cv::line(canvas, p1_start, p1_end, { 255,200,0 }, 5);
    cv::line(canvas, p1_end, p2_end, { 255,200,0 }, 5);
    cv::line(canvas, p2_end, p3_end, { 255,200,0 }, 5);

    cv::circle(canvas, p1_start, 10, { 0,255,0 }, -1);
    cv::circle(canvas, p1_end, 8, { 0,255,255 }, -1);
    cv::circle(canvas, p2_end, 10, { 0,255,255 }, -1);

    if (hasPath) {
        for (size_t i = 1; i < path.size(); ++i) {
            cv::Point p_prev(
                CENTER_X + path[i - 1].x,
                HEIGHT - path[i - 1].y
            );

            cv::Point p_curr(
                CENTER_X + path[i].x,
                HEIGHT - path[i].y
            );

            cv::line(canvas, p_prev, p_curr, { 255, 0, 0 }, 2);
        }
    }
    cv::imshow("HypnoRobo", canvas);

    // event
    if (mouseClicked) {
        ev.targetClicked = true;
        ev.targetX = mouseX;
        ev.targetY = mouseY;
        mouseClicked = false;
        animIndex = 0.0f;
        animPlaying = true;
        lockedStart = point3; // O anki FK noktasý
        path = generatePath(lockedStart,{ ev.targetX, ev.targetY },10000,0.3f,0.4f);
        ev.path = path;
        hasPath = true;
    }


    return ev;
}
