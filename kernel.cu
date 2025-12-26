#include "cuda_runtime.h"
#include "device_launch_parameters.h"
#include <stdio.h>
#include <math.h>
#include "Robot.h" 
#include "Anim.h"
#include <vector>
#include <opencv2/opencv.hpp>


using namespace std;


//1.5707963268 = 90 derece
__global__ void solveIK(Angles* angles, int maxIter, float epsilon) {
    bool panicc = false;
    float adjustFactor = 1.5707963268 / 500;
    int targNum = blockIdx.x * blockDim.x + threadIdx.x;
    if (targNum >= 10000) return;
    // data okuma
    float t1 = angles->t1rad;
    float t2 = angles->t2rad;
    float t3 = angles->t3rad;

    //float targetX = angles->targetX;
    //float targetY = angles->targetY;
    float targetX = angles->targXvalues_d[targNum];
    float targetY = angles->targYvalues_d[targNum];

    const float L1 = 250.0f;
    const float L2 = 250.0f;
    const float L3 = 100.0f;

    float curX, curY;
    float ex, ey;

    float J[6];       // 2x3 Jacobian
    float JJT[4];     // 2x2 (J * Jt)
    float JJT_inv[4]; // 2x2 Inverse
    float dTheta[3];

    for (int i = 0; i < 2000; i++) {

        // ileri kinematik
        float sum1 = t1;
        float sum2 = t1 + t2;
        float sum3 = t1 + t2 + t3;

        float s1, c1, s2, c2, s3, c3;
        __sincosf(sum1, &s1, &c1); //aynı anda sin ve cosu hesaplayabiliyormuş kral
        __sincosf(sum2, &s2, &c2);//(hem sum1'e erişim teke düşüyor hem de taylor serisi gibi yöntemlerle katsayılar paylaştırılıp
        __sincosf(sum3, &s3, &c3);//optimize ediyor hem de ayrı ayrı komut talimatı vermiş olmuyosun...) 
        //test ettim ama sanki daha yavaş ama yine de daha havalı olduğundan kullancam
/*
        float c1 = cos(sum1), s1 = sin(sum1);
        float c2 = cos(sum2), s2 = sin(sum2);
        float c3 = cos(sum3), s3 = sin(sum3); //c3=cos(t1+t2+t3) zaten başka ihtiyacımız yok
*/


        curX = L3 * c3 + L2 * c2 + L1 * c1;
        curY = L3 * s3 + L2 * s2 + L1 * s1;
        float j1_y = L1 * sin(t1);
        // hata
        ex = targetX - curX;
        ey = targetY - curY;

        // karelerinin toplamının karekökü SRSS-method (Square Root of Sum of Squares) her zaman kullanışlıdır
        if (sqrtf(ex * ex + ey * ey) < epsilon) break;


        // jacobian
        // J11, J12, J13 (dx/dtheta)
        J[0] = -L1 * s1 - L2 * s2 - L3 * s3;
        J[1] = -L2 * s2 - L3 * s3;
        J[2] = -L3 * s3;
        // J21, J22, J23 (dy/dtheta)
        J[3] = L1 * c1 + L2 * c2 + L3 * c3;
        J[4] = L2 * c2 + L3 * c3;
        J[5] = L3 * c3;

        // J * J^T 2x2 (küçük matris olduğundan manuel hesap daha hızlı ki zaten device function çalışmıyor nedense...)
        JJT[0] = J[0] * J[0] + J[1] * J[1] + J[2] * J[2];
        JJT[1] = J[0] * J[3] + J[1] * J[4] + J[2] * J[5];
        JJT[2] = JJT[1]; // Simetri
        JJT[3] = J[3] * J[3] + J[4] * J[4] + J[5] * J[5];

        // Levenberg–Marquardt algorithm , damped least-squares (DLS) olarakta bilinir:JT(J*JT + LAMBDA^2*I)^-1
        float lambda = 150.0f; // sönümleme katsayısı
        float a = JJT[0] + lambda * lambda;
        float b = JJT[1];
        float c = JJT[2];
        float d = JJT[3] + lambda * lambda;
        
        float det = a * d - b * c;

        if (fabs(det) < 1e-5) { //nerdeyse 0
            // Singularity durumunda hareketi durdur
            JJT_inv[0] = 0; JJT_inv[1] = 0;
            JJT_inv[2] = 0; JJT_inv[3] = 0;   
        }   //buna benzer bir durdurmayı alt bölge içinde yap!!!!!!!!!!!!!!!!
        else {
            float invDet = 1.0f / det; //cramer kuralı
            JJT_inv[0] = d * invDet;
            JJT_inv[1] = -b * invDet;
            JJT_inv[2] = -c * invDet;
            JJT_inv[3] = a * invDet;
        }

        // delTheta = J^T * JJT_inv * error
        // önce vec = JJT_inv * error çünkü (AB)C=A(BC): 2x2 * 2x1
        float vecX = JJT_inv[0] * ex + JJT_inv[1] * ey;
        float vecY = JJT_inv[2] * ex + JJT_inv[3] * ey;

        // şimdi J^T * vec
        dTheta[0] = J[0] * vecX + J[3] * vecY;
        dTheta[1] = J[1] * vecX + J[4] * vecY;
        
        dTheta[2] = J[2] * vecX + J[5] * vecY;

        // güncelleme
        float lr = 0.1f; // learning rate


        float chg1 = dTheta[0] * lr;
        if (chg1 > 0.05f) chg1 = 0.05f; //abs fonksiyonu çalışıyor mu bilmiyorum garantiye alalım
        if (chg1 < -0.05f) chg1 = -0.05f;
        if (j1_y < 1) t1 += 0.01;
        else t1 += chg1;
        

        float chg2 = dTheta[1] * lr;
        if (chg2 > 0.05f) chg2 = 0.05f;
        if (chg2 < -0.05f) chg2 = -0.05f;
        t2 += chg2;

        float chg3 = dTheta[2] * lr;
        if (chg3 > 0.05f) chg3 = 0.05f;
        if (chg3 < -0.05f) chg3 = -0.05f;
        else t3 += chg3;
        



    }
    
    // sonuçları global structa kaydet


    angles->t1_d[targNum] = t1;
    angles->t2_d[targNum] = t2;
    angles->t3_d[targNum] = t3;

    

    // FK hesapla
    angles->x = L3 * cos(t1 + t2 + t3) + L2 * cos(t1 + t2) + L1 * cos(t1);
    angles->y = L3 * sin(t1 + t2 + t3) + L2 * sin(t1 + t2) + L1 * sin(t1);

}


Angles h_angles;
Angles* d_angles;

void IK_GPU_Launch() {


    solveIK << <42, 256 >> > (d_angles, 2000, 0.5f);

    cudaError_t err = cudaGetLastError();
    if (err != cudaSuccess) {
        printf("CUDA Launch Error: %s\n", cudaGetErrorString(err));
        return;
    }

    cudaDeviceSynchronize();

    state = WAIT; 
    
}

void updateTargetOnGPU(AnimEvent ev) {
    h_angles.targetX = newTargX;
    h_angles.targetY = newTargY;

    float* h_targX = new float[10000];
    float* h_targY = new float[10000];

    for (int i = 0; i < 10000; ++i) {
        h_targX[i] = ev.path[i].x;
        h_targY[i] = ev.path[i].y;
    }
    cudaMemcpy(h_angles.targXvalues_d,h_targX,10000 * sizeof(float),cudaMemcpyHostToDevice);
    cudaMemcpy(h_angles.targYvalues_d, h_targY, 10000 * sizeof(float), cudaMemcpyHostToDevice);
    
    cudaMemcpy(d_angles, &h_angles, sizeof(Angles), cudaMemcpyHostToDevice);
    delete[] h_targX;
    delete[] h_targY;
    state = SOLVE_IK;
    
}

int main() {
    AnimEvent ev;
    WorkSpace workspace;

    h_angles.set(90, 90, 90);
    h_angles.targetX = 50;
    h_angles.targetY = 100;

    cudaMalloc(&d_angles, sizeof(Angles));
    cudaMalloc(&h_angles.t1_d, 10000 * sizeof(float));
    cudaMalloc(&h_angles.t2_d, 10000 * sizeof(float));
    cudaMalloc(&h_angles.t3_d, 10000 * sizeof(float));
    cudaMalloc(&h_angles.targXvalues_d, 10000 * sizeof(float));
    cudaMalloc(&h_angles.targYvalues_d, 10000 * sizeof(float));
    cudaMemcpy(d_angles, &h_angles, sizeof(Angles), cudaMemcpyHostToDevice);
    float* h_targX = new float[10000];
    float* h_targY = new float[10000];

    state = WAIT;
    AnimInit();


    while (true) {
        if (state == WAIT) {
            cudaMemcpy(&h_angles, d_angles, sizeof(Angles), cudaMemcpyDeviceToHost);
            cudaMemcpy(h_t1, h_angles.t1_d,10000 * sizeof(float),cudaMemcpyDeviceToHost);
            cudaMemcpy(h_t2, h_angles.t2_d, 10000 * sizeof(float), cudaMemcpyDeviceToHost);
            cudaMemcpy(h_t3, h_angles.t3_d, 10000 * sizeof(float), cudaMemcpyDeviceToHost);

            ev = AnimFrame(h_angles);
            
            if (ev.targetClicked) {
                newTargX = ev.targetX;
                newTargY = ev.targetY;
                state = UPDATE;
            }
        }
        else if (state == UPDATE) {


            h_angles.targetX = newTargX;
            h_angles.targetY = newTargY;

            for (int i = 0; i < 10000; ++i) {
                h_targX[i] = ev.path[i].x;
                h_targY[i] = ev.path[i].y;
            }

            cudaMemcpy(h_angles.targXvalues_d, h_targX, 10000 * sizeof(float), cudaMemcpyHostToDevice);
            cudaMemcpy(h_angles.targYvalues_d, h_targY, 10000 * sizeof(float), cudaMemcpyHostToDevice);

            cudaMemcpy(d_angles, &h_angles, sizeof(Angles), cudaMemcpyHostToDevice);

            state = SOLVE_IK;
        }
        else if (state == SOLVE_IK) {
            IK_GPU_Launch();
        }

        if (cv::waitKey(1) == 'q')
            break;
    }
    delete[] h_targX;
    delete[] h_targY;
    cudaFree(h_angles.t1_d);
    cudaFree(h_angles.t2_d);
    cudaFree(h_angles.t3_d);
    cudaFree(h_angles.targXvalues_d);
    cudaFree(h_angles.targYvalues_d);
    cudaFree(d_angles);
    cudaFree(d_angles);
    return 0;
}