
#include <ros/ros.h>
#include <geometry_msgs/Twist.h> 
#include <ros/console.h>
#include <queue>
#include <vector>
#include "std_msgs/String.h"
#include <fstream>
#include <nav_msgs/Odometry.h>  // Include nav_msgs/Odometry for /odom topic
#include <tf/transform_datatypes.h>
#include <nav_msgs/Path.h>
#include <cmath>
#include <sensor_msgs/LaserScan.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <iostream>
#include <sensor_msgs/Imu.h>

class state_pose{ // the values we try to estimate and keep track fo certaion values 
    public:
        double x;
        double y;
        double theta;
        double x_vel;
        double y_vel;
        double w;
        double acc_x;
        double acc_y;
    state_pose(double x =0.0,double y = 0.0,double theta = 0.0,double x_vel = 0.0,double y_vel=0.0,double w = 0.0 ,double acc_x =0.0,double acc_y = 0.0)
    {
        this->x=x;
        this->y=y;
        this->theta=theta;
        this->x_vel=x_vel;
        this->y_vel=y_vel;
        this->w=w;
        this->acc_x=acc_x;
        this->acc_y=acc_y;
    }

    
};


double sensor_x = 0.0;
double sensor_y = 0.0;
double sensor_z = 0.0;
double current_theta =0.0;
double sensor_x_vel = 0.0;
double sensor_y_vel = 0.0;
double sensor_yaw = 0.0;
double sensor_acc_x = 0.0;
double sensor_acc_y = 0.0;
double sensor_acc_z = 0.0;
double control_input_x = 0.0;
double control_input_y = 0.0;
double control_input_w = 0.0;
//this gets the sensor data of the x,y pose and the sensor_x_vel,sensor_y_vel
void odomcallback(const nav_msgs::Odometry::ConstPtr& msg)
{
    sensor_x=msg->pose.pose.position.x;
    sensor_y=msg->pose.pose.position.y;

    sensor_x_vel = msg->twist.twist.linear.x;
    sensor_y_vel = msg->twist.twist.linear.y;

    double current_yaw = tf::getYaw(msg->pose.pose.orientation);
    current_theta = current_yaw;
        
}
double ax=0.0;
double ay=0.0;
//this fucntion will gte the imu data to get the accleration of x,y and the angular theta 
void imucallback(const sensor_msgs::Imu::ConstPtr& msg)
{
    sensor_acc_x=msg->linear_acceleration.x;
    sensor_acc_y=msg->linear_acceleration.y;
    sensor_acc_z = msg->angular_velocity.z;

}
//Get the controler veloecity
double twist_linear_x = 0.0;
double twist_linear_y = 0.0;
double twist_angular_z = 0.0;

void controllerCallback(const geometry_msgs::Twist::ConstPtr &msg) {
    twist_linear_x = msg->linear.x;
    twist_linear_y = msg->linear.y;
    twist_angular_z = msg->angular.z;

    // Optional: print for debugging
    ROS_INFO("Received cmd_vel -> linear_x: %f, linear_y: %f, angular_z: %f",
             twist_linear_x, twist_linear_y, twist_angular_z);
}


int main(int argc,char **argv)
{
    ros::init(argc,argv,"KF_NODE");
    ros::NodeHandle n;
    ros::Subscriber imu_sub = n.subscribe("/imu",10,imucallback);
    ros::Subscriber control_sub = n.subscribe("/key_input",10,controllerCallback);
    ros::Subscriber _sub = n.subscribe("/raw_odom",10,odomcallback);
    ros::Publisher state = n.advertise<nav_msgs::Odometry>("state_estimate",10);

    double estimate_x_pose = 0.0;
    double estimate_y_pose = 0.0;
    double estimate_theta = 0.0;
    double estimate_x_vel = 0.0;
    double estimate_y_vel = 0.0;
    double estimate_yaw = 0.0;
    double estimate_acc_x = 0.0;
    double estimate_acc_y = 0.0;
    double K_linear = 1.2;
    double K_angular =1.2;

    std::vector<std::vector<double>> P {
        {1, 0 ,0 ,0 ,0 ,0 ,0 ,0},
        {0, 1.2 ,0 ,0 ,0 ,0 ,0 ,0},
        {0, 0 ,1 ,0 ,0 ,0 ,0 ,0},
        {0, 0 ,0 ,1.1 ,0 ,0 ,0 ,0},
        {0, 0 ,0 ,0 ,1 ,0 ,0 ,0},
        {0, 0 ,0 ,0 ,0 ,1 ,0 ,0},
        {0, 0 ,0 ,0 ,0 ,0 ,1.5 ,0},
        {0, 0 ,0 ,0 ,0 ,0 ,0 ,1},

    };
    std::vector<std::vector<double>> Q = {
    {0.01,0,0,0,0,0,0,0},   // position x
    {0,0.01,0,0,0,0,0,0},   // position y
    {0,0,0.05,0,0,0,0,0},   // velocity x
    {0,0,0,0.1,0,0,0,0},
    {0,0,0,0,0.1,0,0,0},
    {0,0,0,0,0,0.05,0,0},
    {0,0,0,0,0,0,0.2,0},
    {0,0,0,0,0,0,0,0.2},
    };

    std::vector<std::vector<double>> H=
    {
        {1,0,0,0,0,0,0,0},
        {0,1,0,0,0,0,0,0},
        {0,0,1,0,0,0,0,0},
        {0,0,0,1,0,0,0,0},
        {0,0,0,0,1,0,0,0},
        {0,0,0,0,0,1,0,0},
        {0,0,0,0,0,0,1,0},
        {0,0,0,0,0,0,0,1},
    };
    std::vector<std::vector<double>> C =
    {
        {1,0,0,0,0,0,0,0},
        {0,1,0,0,0,0,0,0},
        {0,0,1,0,0,0,0,0},
        {0,0,0,1,0,0,0,0},
        {0,0,0,0,1,0,0,0},
        {0,0,0,0,0,1,0,0},
        {0,0,0,0,0,0,1,0},
        {0,0,0,0,0,0,0,1}
    };

    std::vector<std::vector<double>> R = {
    {1.0, 0,    0,    0,    0,    0,    0,    0},   
    {0,    1.0, 0,    0,    0,    0,    0,    0},  
    {0,    0,    1.0, 0,    0,    0,    0,    0},   
    {0,    0,    0,    0.05, 0,    0,    0,    0},
    {0,    0,    0,    0,    0.05, 0,    0,    0},
    {0,    0,    0,    0,    0,    0.05, 0,    0},
    {0,    0,    0,    0,    0,    0,    0.1, 0},
    {0,    0,    0,    0,    0,    0,    0,    0.1}
    };

    std::vector<std::vector<double>> H_transpose(8,std::vector<double>(8,0.0));
    for(int i = 0 ; i < H.size() ; i++)
    {
        for(int j = 0 ;j<H[0].size();j++)
        {
            H_transpose[i][j]=H[j][i];//create H transpose
        }
    }
    std::vector<double> state_vector {estimate_x_pose,estimate_y_pose,estimate_theta,estimate_x_vel,estimate_y_vel,estimate_yaw,estimate_acc_x,estimate_acc_y};
    ros::Time last_time = ros::Time::now();
    std::vector<double> first_state(8,0.0);
    ros::Publisher kf_odom_state = n.advertise<nav_msgs::Odometry>("state_estimate",10);
    first_state = state_vector;
    
    ros::Rate loop(30);
    while(ros::ok())
    {
        ros::spinOnce();
        ros::Time current_time = ros::Time::now();
        ros::Duration  delta_time = current_time - last_time;
        float dt =  delta_time.toSec();
        last_time = current_time;
        std::cout << " dt: " << dt << std::endl;
        //---------------Get acceleration for control inputs-----------------
        /*
        double v_forward_current = state_vector[3] * cos(state_vector[2]) +  state_vector[4] * sin(state_vector[2]);
        double v_el_error = (twist_linear_x -  v_forward_current );

        double a_forward = K_linear * v_el_error;
        double MAX_LINEAR_ACC = 0.5;
        double MAX_ANGULAR_ACC = 1.5;
        a_forward =  std::max(-MAX_LINEAR_ACC,std::min(MAX_ANGULAR_ACC),a_forward);

        control_input_x = a_forward *cos(state_vector[2]);
        control_input_y = a_forward *sin(state_vector[2]);
        */

        control_input_x = K_linear * (twist_linear_x - state_vector[3]);
        control_input_y = K_linear * (twist_linear_y - state_vector[4]);
        control_input_w = K_angular * (twist_angular_z - state_vector[5]);
        std::vector<double> new_state(8,0.0);
        std::vector<std::vector<double>> A =
        {
        {1.0, 0.0, 0.0, dt, 0.0, 0.0, 0.5*(std::pow(dt,2)), 0.0},
        {0.0 , 1.0 , 0.0 , 0.0 , dt , 0.0 , 0.0 , 0.5*(std::pow(dt,2))},
        {0.0 , 0.0 , 1.0 , 0.0 , 0.0 , dt , 0.0 , 0.0},
        {0.0 , 0.0 , 0.0 , 1.0 , 0.0 , 0.0 , dt , 0.0},
        {0.0 , 0.0 , 0.0 , 0.0 , 1.0 , 0.0 , 0.0 , dt},
        {0.0 , 0.0 , 0.0 , 0.0 , 0.0 , 1.0 , 0.0 , 0.0},
        {0.0 , 0.0 , 0.0 , 0.0 , 0.0 , 0.0 , 1.0 , 0.0},
        {0.0 , 0.0 , 0.0 , 0.0 , 0.0 , 0.0 , 0.0 , 1.0}
        };//8x8 A matrix

        std::vector<std::vector<double>>A_transpose (8,std::vector<double>(8,0));//Gte A transpose
        for(int i =0;i<A_transpose.size();i++)
        {
            for(int j =0;j<A_transpose[0].size();j++)
            {
                A_transpose[i][j]=A[j][i];
            }
        }

        std::vector<std::vector<double>> B = {
            {0.5*(std::pow(dt,2)),0.0,0.0},
            {0.0,0.5*(std::pow(dt,2)),0.0},
            {0.0,0.0,0.5*(std::pow(dt,2))},
            {dt,0.0,0.0},
            {0.0,dt,0.0},
            {0.0,0.0,dt},
            {1.0,0.0,0.0},
            {0.0,1.0,0.0}
        };//8x3 B matrix 
        
        std::vector<double> U = {control_input_x,control_input_y,control_input_w};
       
        for(int i = 0 ;i<A.size();i++)
        {
            for(int j = 0 ; j<A[0].size();j++)
            {
                new_state[i]+= A[i][j] * state_vector[j];
                //how the internal system chnages witout external input from control U 
            }
        }
        for(int j = 0 ;j<first_state.size();j++)
        {
            std::cout << "first state[" << j << "]: " << first_state[j] << std::endl;//display the firts vector 
        }
        for(int i = 0; i < state_vector.size(); i++) 
        {
            std::cout << "state[" << i << "]: " << state_vector[i] << std::endl; // display the new vector 
        }

        for(int i = 0 ; i< B.size();i++)
        {
            for(int j = 0 ; j <B[0].size();j++)
            {
                new_state[i]+=B[i][j] * U[j];
            }
        }

        state_vector=new_state;// we update the state vector before taking measurements 
        //start of the predicted covariance P matrix
        std::vector<std::vector<double>> temp_P(8,std::vector<double>(8,0.0));

        for(int i = 0 ; i < 8;i++){
            for(int j = 0 ; j < 8; j++)
            {
                for(int k = 0 ; k <8 ; k++)
                {
                    temp_P[i][j]+=A[i][k] * P[k][j];
                     //P isnt the current but the previous P matrix so we use it here 
                     /*
                        A * P k-1 
                        store this result in temp
                     */


                }

            }
               
        }
        std::vector<std::vector<double>> new_P (8, std::vector<double>(8, 0.0));//here we start to build the New P covaricne 
        
        for(int i  = 0;i<8;i++)
        {
            for(int j = 0 ; j<8;j++)
            {
                for(int k =0 ; k < 8;k++)
                {
                    new_P[i][j] += temp_P[i][k] * A_transpose[k][j]; // < Dot product 
                    /*
                        here we get the new P matrix 
                        temp_P =  A * P k-1 
                        so this step is 
                         A * P k-1 * A^T
                         temp_P * A^T

                    */
                }
               
            }
        }
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 8; ++j) {
                new_P[i][j] += Q[i][j];
                /*
                     A * P k-1 * A^T + Q we are adding Q to this step 
                */
            }
        }

        P = new_P;//update P to hold the new P matrix
        std::cout << "Covariance Matrix P:" << std::endl;
        for (int i = 0; i < P.size(); ++i) {
            for (int j = 0; j < P[i].size(); ++j) {
                std::cout << P[i][j] << "\t";
            }
            std::cout << std::endl;
        }
        //end of getting P wihtout measurment 

        // Start of kalmna gain 
        std::vector<std::vector<double> > PH_Transpose (8, std::vector<double>(8, 0.0));

        for(int i = 0 ;i<8;i++)
        {
            for(int j = 0 ; j < 8 ; j++)
            {
                for(int k = 0 ; k<8;k++)
                {
                    PH_Transpose[i][j]+= P[i][k] * H_transpose[k][j];
                }
            }
        }
        // end of P * H^T
        std::vector<std::vector<double> > HPH_Transpose (8, std::vector<double>(8, 0.0));
        for(int i = 0 ;i<8;i++)
        {
            for(int j = 0 ; j < 8 ; j++)
            {
                for(int k = 0 ; k<8;k++)
                {
                    HPH_Transpose[i][j]+= H[i][k] * PH_Transpose[k][j];
                    // H * P * H^T
                }
            }
        }

        std::vector<std::vector<double> > HPHTR (8, std::vector<double>(8, 0.0));
        /*
            HPHTR
            = H by P by H^T + R (bottom matrix for kalman Gain)
        */
        for(int i = 0 ;i<8;i++)
        {
            for(int j = 0 ; j < 8 ; j++)
            {
                for(int k = 0 ; k<8;k++)
                {
                    HPHTR[i][j]=  HPH_Transpose[i][j] + R[i][j];
                    // H * P * H^T
                }
            }
        }

        /*
            kalman Gain = P * H^T / H * P * H^T + R
        
        */
       //Here we set up the gaussian jacob

       int n =  HPHTR.size(); // number of rows/columns
        std::vector<std::vector<double>> aug(n, std::vector<double>(2*n, 0.0));

        // Step 1 — Build augmented matrix
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                aug[i][j] =  HPHTR[i][j];             // Left side
                aug[i][j + n] = (i == j) ? 1.0 : 0.0;  // Right side: identity
            }
        }

        // Step 2 — Gauss-Jordan elimination
        for (int i = 0; i < n; ++i) {
            double diag = aug[i][i];
            if (diag == 0.0) throw std::runtime_error("Matrix is singular");

            for (int j = 0; j < 2*n; ++j)
                aug[i][j] /= diag;

            for (int k = 0; k < n; ++k) {
                if (k == i) continue;
                double factor = aug[k][i];
                for (int j = 0; j < 2*n; ++j)
                    aug[k][j] -= factor * aug[i][j];
            }
        }

        // Step 3 — Extract inverse
        std::vector<std::vector<double>> HPHTR_inv(n, std::vector<double>(n, 0.0));
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                HPHTR_inv[i][j] = aug[i][j + n];
            }
        }

        std::vector<std::vector<double>> K_gain (8,std::vector<double>(8,0.0));
        for(int i = 0 ; i < 8 ; i++)
        {
            for(int j =0 ; j<8 ; j++)
            {
                for(int k = 0 ; k < 8 ; k++)
                {
                    K_gain[i][j]+=PH_Transpose[i][k] * HPHTR_inv[k][j];
                }
            }
        }
        //New observations 
        std::vector<double> Y = {sensor_x,sensor_y,current_theta,sensor_x_vel,sensor_y_vel,sensor_acc_z,sensor_acc_x,sensor_acc_y};
        std::vector<double> Yk (8,0.0);
        for(int i = 0 ; i< 8;i++)
        {
            for(int j = 0 ; j < 8 ; j++)
            {   
                Yk[i] += C[i][j] * Y[j];

            }
        }

        //calculate the current state 
        std::vector<double> HX (8,0.0);
        for(int i =0;i<8;i++)
        {
            for(int j = 0 ; j<8;j++)
            {
               
                    HX[i]+= H[i][j] * state_vector[j]; 

                
                
            }
        }


        std::vector<double> YminusHX (8,0.0);
        for(int i = 0 ; i < 8 ; i++)
        {
            YminusHX[i]= Yk[i]-HX[i];
        }
        //kalman gain usage
        
        std::vector<double> K_YKH (8,0.0);
        for(int i = 0 ; i < 8 ; i++)
        {
            for(int j = 0 ; j < 8 ; j++)
            {
                K_YKH[i] += K_gain[i][j] * YminusHX[j];

            }
        }
        std::vector<double> state_kalman (8,0.0);
    
        for(int i = 0;i<8;i++)
        {
            state_kalman[i]=state_vector[i] + K_YKH[i];
        }

        std::vector<double> current_state (8,0.0);
        for(int i = 0;i<8;i++)
        {
            
                current_state[i] = state_kalman[i];
            
        }

     
        state_vector = current_state;
        //Update the Process convariance matrix
        std::vector<std::vector<double>> PK(8, std::vector<double>(8, 0.0));

        std::vector<std::vector<double>> I=
        {
            {1,0,0,0,0,0,0,0},
            {0,1,0,0,0,0,0,0},
            {0,0,1,0,0,0,0,0},
            {0,0,0,1,0,0,0,0},
            {0,0,0,0,1,0,0,0},
            {0,0,0,0,0,1,0,0},
            {0,0,0,0,0,0,1,0},
            {0,0,0,0,0,0,0,1},
        };
        std::vector<std::vector<double>> KH (8,std::vector<double>(8,0.0));
        for(int i =0;i<8;i++)
        {
            for(int j = 0;j<8;j++)
            {
                for(int k =0;k<8;k++)
                {
                    KH[i][j]+= K_gain[i][k] * H[k][j];

                }

            
            }
        }

        std::vector<std::vector<double>> I_KH (8,std::vector<double>(8,0.0));
        for(int i = 0 ; i< 8 ;i++)
        {
            for(int j = 0 ;j < 8 ; j++)
            {
                for(int k = 0 ; k < 8 ; k++)
                {
                    I_KH[i][j] = I[i][j] - KH[i][j];
                }
            }
        }
        for(int i =0;i<8;i++)
        {
            for(int j = 0;j<8;j++)
            {
                for(int k =0;k<8;k++)
                {
                    PK[i][j]+= I_KH[i][k] * P[k][j];

                }

            
            }
        }
        P=PK;//update P so we pass it to the next loop 
        // ------------------------ PUBLISH STATE AS ODOM ------------------------
        nav_msgs::Odometry odom_msg;
        odom_msg.header.stamp = ros::Time::now();
        odom_msg.header.frame_id = "odom"; //parent and child relationship
        odom_msg.child_frame_id = "base_link";
        odom_msg.pose.pose.position.x = state_vector[0]; // x pose
        odom_msg.pose.pose.position.y = state_vector[1];// y pose
        odom_msg.pose.pose.position.z = 0.0;
        // yaw -> quaternion
        tf2::Quaternion q;
        q.setRPY(0, 0, state_vector[2]);  // theta from state make it inot yaw
        odom_msg.pose.pose.orientation.x = q.x();
        odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z();
        odom_msg.pose.pose.orientation.w = q.w();

        odom_msg.twist.twist.linear.x = state_vector[3];
        odom_msg.twist.twist.linear.y = state_vector[4];
        odom_msg.twist.twist.angular.z = state_vector[5];



        // publish
        kf_odom_state.publish(odom_msg);




        loop.sleep();

    }

}

