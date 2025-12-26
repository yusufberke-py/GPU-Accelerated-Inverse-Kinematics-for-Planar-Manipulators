#pragma once
#define __device__
#define __host__
#include <stdio.h>
#include <iostream>
#include <vector>
using namespace std;

extern enum State {
	WAIT,
	SOLVE_IK,
	UPDATE
};

extern State state;
extern bool animBreak;
extern const int L1; //pixel (25cm = 250pixel)
extern const int L2;
extern const int L3;
extern bool isLoop;
extern float newTargX;
extern float newTargY;
extern float* h_t1;
extern float* h_t2;
extern float* h_t3;
struct Angles { //angles ama içinde pointte olsun diye ekleme yaptým edit: artýk içinde her þey var angle'dan çýktý
private:
	float t1, t2, t3; //derece
	
public:
	float x;
	float y;
	float targetX, targetY;
	float* targXvalues_d;
	float* targYvalues_d;
	float* t1_d;
	float* t2_d;
	float* t3_d;
	float t1rad, t2rad, t3rad; //radyan
	float tethaArray[3];

	__host__ __device__
	void set(float a, float b, float c) {
		t1 = a; //1. eklem açýsý (baza baðlý olan)
		t2 = b;
		t3 = c;
		degree2rad();
		tethaArray[0] = t1rad;
		tethaArray[1] = t2rad;
		tethaArray[2] = t3rad;
	}
	__host__ __device__
	void degree2rad() {
		t1rad = t1 * 3.14159265358979323846 / 180;
		t2rad = t2 * 3.14159265358979323846 / 180;
		t3rad = t3 * 3.14159265358979323846 / 180;
	}
};

extern Angles;


extern int totalLenght;

struct Point2d {
	float x;
	float y;
};

struct Block { // þuan kullanýlmýyor ileride engel için belki
	float r; // yarýçap
	float x, y; //konumu
};
vector<Point2d> generatePath(const Point2d& start, const Point2d& target, int sampleCount, float tangentScale, float curveStrength);

class WorkSpace {
public:
	float workSpaceRadius;
	
	float windowSizeX;
	float windowSizeY;
	vector<Block> blocks;

	Point2d calculateFKPoint(int pointNumber, Point2d& point, int l1, int l2, int l3, Angles angles);
	void handleFinalDest(int x, int y);
	void addBlock(float x, float y, float r);
	vector<Point2d> routePlanning(const Angles& angles,float targetX,float targetY);

	WorkSpace();

};
