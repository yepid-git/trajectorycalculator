#include <iostream>
#include <cmath>





class trajectorycalculator{
    private:
    const double height = 0.4127246;
    const double g = -9.81;
    const double m = 0.445;   
    const double PI = 3.14159;

    //adjust codrag if needed
    const double codrag = 0.4;
    const double K = 0.5*codrag*PI*0.075057*0.075057*1.225;

    int RPM = 0; 
    double velocity = 0;

    float efficiency = 0;

    float d = 0;

    int theta = 0;

    public: 

    double todegrees(int angle){
        return angle*PI/180.0;
    }



    trajectorycalculator(){

        std::cout << "Select RPM: " << std::endl;
        std::cin >> RPM;
        std::cin.clear();
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(),'\n');

        std::cout << "Distance from Goal: " << std::endl;
        std::cin >> d;
        std::cin.clear();
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(),'\n');

        std::cout << "Efficiency: " << std::endl;
        std::cin >> efficiency;
        std::cin.clear();
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(),'\n');

        std::cout << "Angle (45-65): " << std::endl;
        std::cin >> theta;
        std::cin.clear();
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(),'\n');

        velocity = ((RPM/60)*(0.1016*PI))*0.5 + ((RPM*2.5/60)*(0.0254*PI))*0.5;
    }



    trajectorycalculator(double rotspeed, double distance, int angle){
        RPM = rotspeed;
        d = distance;
        theta = angle;
        //tangential velocity assumed to be average of big and small wheels, weight for each
        //assumed to be 0.5, might need adjustment
        velocity = ((RPM/60)*(0.1016*PI))*0.5 + ((RPM*2.5/60)*(0.0254*PI))*0.5;
    }

    void reset(){
        RPM = 0;
        efficiency = 0;
        theta = 0;
        d = 0;
    }



    /* lowk didnt need ts :/
    void setRPM(int speed){
        RPM = speed;
    }

    void setDistance(double distance){
        d = distance;
    }

    void setEfficiency(float eff){
        efficiency = eff;
    }

    void setTheta(int angle){
        theta = angle;
    }
    */

    //a = -g + kv^2/m
    void CalculateTrajectory(){

        int i = 0;
        double posx = 0;
        double vx = velocity*::cos(todegrees(theta));
        double ax = -K*(vx*vx)/m; 

        double posy = height;
        double vy = velocity*std::cos(todegrees(theta));
        double ay = g + K*(vy*vy)/m;

        float t_int = 0.01;
        float time_elapsed = 0;
        double traveled = 0;
        
        
        while (posx < d){
            posx += vx*t_int;
            vx += ax*t_int;
            ax = -K*(vx*vx)/m;

            posy += vy*t_int;
            vy += ay*t_int;
            (vy > 0) ? ay = g + -K*(vy*vy)/m : ay = g + K*(vy*vy)/m;

            time_elapsed += t_int;

            //checks
            if(posy < 0){
                goto end;
            }

            std::cout << "Step: " << i << std::endl;
            std::cout << "x: " << " " << posx << " " << "vx: " << vx << " " << "ax: " << ax << std::endl;
            std::cout << "y: " << " " << posy << " " << "vy: " << vy << " " << "ay: " << ay << std::endl;
            std::cout << std::endl;
            i++;
        }

        end:
        std::cout << "final position: " << posy  << std::endl;
    }

};




int main() {
    /*
    trajectorycalculator calc(5670, 30, 60);
    */
    trajectorycalculator calc;
    calc.CalculateTrajectory();
    
    return 0;
}
