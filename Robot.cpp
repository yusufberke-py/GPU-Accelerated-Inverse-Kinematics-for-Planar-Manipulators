#include <stdio.h>
#include <iostream>
#include <vector>
#include <cmath>
#include "Robot.h"


State state;
const int L1 = 250;
const int L2 = 250;
const int L3 = 100;
bool isLoop = false;
bool animBreak = false;
int totalLenght = L1 + L2 + L3;
float newTargX = 0;
float newTargY = 0;
using namespace std;
float* h_t1 = new float[10000];
float* h_t2 = new float[10000];
float* h_t3 = new float[10000];
Point2d hermitePoint(const Point2d& P0,const Point2d& P1,const Point2d& T0,const Point2d& T1,float t)
{
	float t2 = t * t;
	float t3 = t2 * t;

	float h00 = 2 * t3 - 3 * t2 + 1;
	float h10 = t3 - 2 * t2 + t;
	float h01 = -2 * t3 + 3 * t2;
	float h11 = t3 - t2;

	Point2d P;
	P.x = h00 * P0.x + h10 * T0.x + h01 * P1.x + h11 * T1.x;
	P.y = h00 * P0.y + h10 * T0.y + h01 * P1.y + h11 * T1.y;

	return P;
}

vector<Point2d> generatePath(
	const Point2d& start,
	const Point2d& target,
	int sampleCount = 10000,
	float speedScale = 0.3f, //eğrinin başlangıç hızının katsayısı
	float curveStrength = 0.4f //eğrinin eğrileşme? gücü
) {
	vector<Point2d> path;
	path.reserve(sampleCount );//bozulursa path.reserve(sampleCount +1) dene ucu ucuna sıkıntı olabilir gibi

	// Ana yön
	Point2d dir{
		target.x - start.x, //eğrinin türevi yani ilk çıkış noktasının yönü
		target.y - start.y
	};

	// Dik vektör (90 derece)
	Point2d normal{
		-dir.y,
		 dir.x
	};

	// Başlangıç ve bitiş teğetleri
	Point2d T0{
		speedScale* dir.x + curveStrength * normal.x,
		speedScale* dir.y + curveStrength * normal.y
	};

	Point2d T1{
		speedScale* dir.x - curveStrength * normal.x,
		speedScale* dir.y - curveStrength * normal.y
	};

	for (int i = 0; i <= sampleCount; ++i) {
		float t = static_cast<float>(i) / sampleCount;
		path.push_back(hermitePoint(start, target, T0, T1, t));
	}

	return path;
}
Point2d WorkSpace::calculateFKPoint(int pointNumber, Point2d& point, int l1, int l2, int l3, Angles angles) { //burada pointNumber hangi kolun uç noktasını istiyorsak o

	point.x = l3 * cos(angles.t1rad + angles.t2rad + angles.t3rad) + l2 * cos(angles.t1rad + angles.t2rad) + l1 * cos(angles.t1rad);//cos fonksiyonu radyan alır
	point.y = l3 * sin(angles.t1rad + angles.t2rad + angles.t3rad) + l2 * sin(angles.t1rad + angles.t2rad) + l1 * sin(angles.t1rad);//biz derece cinsinden işlem yaptığımızdan radyana çevrilmiş halini kullan
	return point;
}

vector<Point2d> WorkSpace::routePlanning(
	const Angles& angles,
	float targetX,
	float targetY)
{
	Point2d start;
	start = calculateFKPoint(3, start, L1, L2, L3, angles);

	Point2d target{ targetX, targetY };

	return generatePath(start, target, 10000, 0.3f,0.4f);
}


void WorkSpace::handleFinalDest(int x, int y)//şuan kullanılmayan bir fonksiyon
{
	if (pow(abs(x),2) + pow(abs(y),2)  > totalLenght * totalLenght) { //mouse dairenin içinde değilse 
		printf("Invalid coordinate");
	}
	else {
		//x-y'yi inverse kinematic için kernele gönder 
		state = UPDATE;
		newTargX = x;
		newTargY = y;
	}
}

WorkSpace::WorkSpace() //constructure
{

	windowSizeX = 1920;
	windowSizeY = L1 + L2 + L3 + 400;
}

