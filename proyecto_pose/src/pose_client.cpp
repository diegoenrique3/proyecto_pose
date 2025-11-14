#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <kinova_msgs/ArmPoseAction.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf/transform_datatypes.h>
#include <geometry_msgs/Quaternion.h>
#include <cmath> // para M_PI
//#include <std_srvs/Empty.h>
#include <kinova_msgs/HomeArm.h>

geometry_msgs::PoseStamped current_pose;
bool pose_received = false;

// Al inicio, se envía al robot a Home
bool ServicioHome(ros::NodeHandle& nh){
    ros::ServiceClient homeClient = nh.serviceClient<kinova_msgs::HomeArm>("/j2n6s300_driver/in/home_arm");
    kinova_msgs::HomeArm srv;

    if (homeClient.call(srv)) {
        ROS_INFO("Brazo enviado a posicion home.");
        return true;
    } else {
        ROS_ERROR("No se pudo llamar al servicio home_arm.");
        return false;
    }
}

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_pose = *msg;       // guarda la pose recibida
    pose_received = true;      // marca que ya tienes datos
}

int main(int argc, char** argv){
    ros::init(argc, argv, "pose_client");
    ros::NodeHandle nh;
    actionlib::SimpleActionClient<kinova_msgs::ArmPoseAction> poseClient("/j2n6s300_driver/pose_action/tool_pose", true);
    poseClient.waitForServer();

    // Evaluar si la solicitud del servicio 'home' fue exitosa
    if (!ServicioHome(nh)) {
        ROS_WARN("Continuando sin haber alcanzado home...");
    }

    double xVar, yVar, zVar;
    double rollVar_deg, pitchVar_deg, yawVar_deg;
    int opcion;
    // Suscripcion a ese tópico para recibir la pose del efector final
    ros::Subscriber sub = nh.subscribe("/j2n6s300_driver/out/tool_pose", 1, poseCallback);
    kinova_msgs::ArmPoseGoal goal;

    while(ros::ok())
    {
        ros::spinOnce(); //procesar callbacks

        if (pose_received)
        {
            std::cout << "Control de 'posicion'(1) u 'orientacion'(2): " << std::endl;
            std::cin >> opcion;
            
            if (opcion == 1)
            {
                std::cout << "Ingrese los incrementos de posición en x y z:" << std::endl;
                std::cin >> xVar >> yVar >> zVar;

                goal.pose.header.stamp = ros::Time::now();
                goal.pose.header.frame_id = "j2n6s300_link_base";
                goal.pose.pose.position.x = current_pose.pose.position.x + xVar;
                goal.pose.pose.position.y = current_pose.pose.position.y + yVar;
                goal.pose.pose.position.z = current_pose.pose.position.z + zVar;
                goal.pose.pose.orientation = current_pose.pose.orientation; 
            }
            else
            {
                std::cout << "Ingrese los incrementos de orientacion en roll pitch yaw:" << std::endl;
                std::cin >> rollVar_deg >> pitchVar_deg >> yawVar_deg;
                
                // Convertir a tf::Quaternion
                tf::Quaternion q(current_pose.pose.orientation.x, current_pose.pose.orientation.y, current_pose.pose.orientation.z, current_pose.pose.orientation.w);

                // Extraer RPY
                double roll, pitch, yaw;
                tf::Matrix3x3(q).getRPY(roll, pitch, yaw);

                // Nuevo RPY en rad
                roll += (rollVar_deg)*(M_PI/180);
                pitch += (pitchVar_deg)*(M_PI/180);
                yaw += (yawVar_deg)*(M_PI/180);

                // Crear cuaternión, contiene los 4 campos
                geometry_msgs::Quaternion qu = tf::createQuaternionMsgFromRollPitchYaw(roll, pitch, yaw);

                goal.pose.header.stamp = ros::Time::now();
                goal.pose.header.frame_id = "j2n6s300_link_base";
                goal.pose.pose.position = current_pose.pose.position;
                goal.pose.pose.orientation = qu;
            }

            poseClient.sendGoal(goal);
            poseClient.waitForResult();

            if(poseClient.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                ROS_INFO("Pose alcanzada!");
            }
            else
            {
                ROS_WARN("Movimiento fallido");
            } 
        }
    }
    return 0;
}
