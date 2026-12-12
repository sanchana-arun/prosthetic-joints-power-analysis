#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>
#include <cmath>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <string>

using namespace std;

enum gait_states{
    // sub phases of STANCE (60%)
    INITIAL_CONTACT,    //0%
    LOADING_RESPONSE,   //0-10%
    MID_STANCE,   //10-30%
    TERMINAL_STANCE,  // 30-50%
    PRE_SWING,   //50-60%

    //sub phases of SWING
    INITIAL_SWING,   //60-73%
    MID_SWING,   //73-87%
    TERMINAL_SWING   //87-100%
};

enum dir{
    RIGHT = 0,
    LEFT = 1
};

enum part{
    HIP = 0,
    KNEE = 1,
    ANKLE = 2
};

struct values{
    gait_states state;
    part joint_part;
    double angle;
    dir directions;
};

double degtorad(double deg){
    return deg * (M_PI / 180.0);
}

double radtodeg(double rad){
    return rad * (180.0 / M_PI);
}


int main(){
    char error[1000];
    mjModel* m = mj_loadXML("two_legs.xml", NULL, error, 1000);
    if(!m){
        cerr << error << "\n"; return 1;
    }
    mjData* d = mj_makeData(m);

    // viewer setup
    if(!glfwInit()){
        cerr << "Could not initialize GLFW\n"; return 1;
    }
    GLFWwindow* window = glfwCreateWindow(1200, 900, "Powered Hip Viewer", NULL, NULL);
    if(!window){
        cerr << "Could not create GLFW window\n";
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    mjvCamera cam;
    mjvOption opt;
    mjvScene scn;
    mjrContext con;

    mjv_defaultCamera(&cam);
    mjv_defaultOption(&opt);
    mjv_defaultScene(&scn);
    mjr_defaultContext(&con);

    int side_cam = mj_name2id(m, mjOBJ_CAMERA, "side");
    if(side_cam >= 0){
        cam.type = mjCAMERA_FIXED;
        cam.fixedcamid = side_cam;
    }

    mjv_makeScene(m, &scn, 2000);
    mjr_makeContext(m, &con, mjFONTSCALE_150);

    values gait_table[3][8];

    // HIP
    gait_table[HIP][INITIAL_CONTACT].angle = degtorad(22.7);
    gait_table[HIP][LOADING_RESPONSE].angle = degtorad(15.1);
    gait_table[HIP][MID_STANCE].angle = degtorad(6.2);
    gait_table[HIP][TERMINAL_STANCE].angle = degtorad(-1.8);
    gait_table[HIP][PRE_SWING].angle = degtorad(-4.8);
    gait_table[HIP][INITIAL_SWING].angle = degtorad(-4.7);
    gait_table[HIP][MID_SWING].angle = degtorad(20.9);
    gait_table[HIP][TERMINAL_SWING].angle = degtorad(35.0);

    // KNEE
    gait_table[KNEE][INITIAL_CONTACT].angle = degtorad(13.6);
    gait_table[KNEE][LOADING_RESPONSE].angle = degtorad(13.3);
    gait_table[KNEE][MID_STANCE].angle = degtorad(12.4);
    gait_table[KNEE][TERMINAL_STANCE].angle = degtorad(13.3);
    gait_table[KNEE][PRE_SWING].angle = degtorad(23.2);
    gait_table[KNEE][INITIAL_SWING].angle = degtorad(35.1);
    gait_table[KNEE][MID_SWING].angle = degtorad(66.1);
    gait_table[KNEE][TERMINAL_SWING].angle = degtorad(49.0);

    // ANKLE
    gait_table[ANKLE][INITIAL_CONTACT].angle = degtorad(5.9);
    gait_table[ANKLE][LOADING_RESPONSE].angle = degtorad(-1.8);
    gait_table[ANKLE][MID_STANCE].angle = degtorad(6.2);
    gait_table[ANKLE][TERMINAL_STANCE].angle = degtorad(15.1);
    gait_table[ANKLE][PRE_SWING].angle = degtorad(18.0);
    gait_table[ANKLE][INITIAL_SWING].angle = degtorad(-15.0);
    gait_table[ANKLE][MID_SWING].angle = degtorad(16.3);
    gait_table[ANKLE][TERMINAL_SWING].angle = degtorad(11.3);

    int joint_id[2][3];
    int actuator_id[2][3];

    joint_id[RIGHT][HIP] = mj_name2id(m, mjOBJ_JOINT, "hip");
    joint_id[RIGHT][KNEE] = mj_name2id(m, mjOBJ_JOINT, "knee");
    joint_id[RIGHT][ANKLE] = mj_name2id(m, mjOBJ_JOINT, "ankle");
    joint_id[LEFT][HIP] = mj_name2id(m, mjOBJ_JOINT, "l_hip");
    joint_id[LEFT][KNEE] = mj_name2id(m, mjOBJ_JOINT, "l_knee");
    joint_id[LEFT][ANKLE] = mj_name2id(m, mjOBJ_JOINT, "l_ankle");

    actuator_id[RIGHT][HIP] = mj_name2id(m, mjOBJ_ACTUATOR, "hip");
    actuator_id[RIGHT][KNEE] = mj_name2id(m, mjOBJ_ACTUATOR, "knee");
    actuator_id[RIGHT][ANKLE] = mj_name2id(m, mjOBJ_ACTUATOR, "ankle");
    actuator_id[LEFT][HIP] = mj_name2id(m, mjOBJ_ACTUATOR, "l_hip");
    actuator_id[LEFT][KNEE] = mj_name2id(m, mjOBJ_ACTUATOR, "l_knee");
    actuator_id[LEFT][ANKLE] = mj_name2id(m, mjOBJ_ACTUATOR, "l_ankle");

    int foot_id_left = mj_name2id(m, mjOBJ_BODY, "l_foot");
    int foot_id_right = mj_name2id(m, mjOBJ_BODY, "foot");

    // cout << "right ankle joint: " << joint_id[RIGHT][ANKLE] << "\nleft knee actuator: " << actuator_id[LEFT][KNEE] << "\n";

    double total_time = 108.0;
    double phase_duration = 0.15;    // (1.2/8)
    double total_power[2][3] = {};
    int steps = 0;
    double avg_power[2][3] = {};
    double live_power[2][3] = {};
    double live_angle[2][3] = {};
    double force = 735.75;    // (75kg body weight * 9.81)
    double horizontal_force = 150.0;
    double ankle_torque = -110.36;   // force * fore foot lever arm

    while(!glfwWindowShouldClose(window) && d->time < total_time){
        mjtNum simstart = d->time;

        while(d->time - simstart < 1.0/60.0 && d->time < total_time){
            int left_phase = static_cast<int>(d->time / phase_duration) % 8;
            int right_phase = (left_phase + 4) % 8;

            int left_next  = (left_phase + 1) % 8;
            int right_next = (right_phase + 1) % 8;
            double alpha = fmod(d->time, phase_duration)/phase_duration;

            for(int j = 0; j < 3; j++){
                // d->ctrl[actuator_id[LEFT][j]] = gait_table[j][left_phase].angle;
                // d->ctrl[actuator_id[RIGHT][j]] = gait_table[j][right_phase].angle;

                /* target = (1.0 - alpha) * current angle + alpha * next angle (linearly interpolating the angles) */
                d->ctrl[actuator_id[LEFT][j]] = (1.0 - alpha)*gait_table[j][left_phase].angle + alpha*gait_table[j][left_next].angle;
                d->ctrl[actuator_id[RIGHT][j]] = (1.0 - alpha)*gait_table[j][right_phase].angle + alpha*gait_table[j][right_next].angle;
            }

            if(left_phase <= PRE_SWING){
                d->xfrc_applied[6 * foot_id_left + 2] = force;
            }
            else{
                d->xfrc_applied[6 * foot_id_left + 2] = 0.0;
            }

            if(left_phase == TERMINAL_STANCE || left_phase == PRE_SWING){
                d->xfrc_applied[6 * foot_id_left + 4] = ankle_torque;
            }
            else{
                d->xfrc_applied[6 * foot_id_left + 4] = 0.0;
            }
            

            if(right_phase <= PRE_SWING){
                d->xfrc_applied[6 * foot_id_right + 2] = force;
                d->xfrc_applied[6 * foot_id_right + 0] = horizontal_force;
            }
            else{
                d->xfrc_applied[6 * foot_id_right + 2] = 0.0;
                d->xfrc_applied[6 * foot_id_right + 0] = 0.0;
            }

            if(right_phase == TERMINAL_STANCE || right_phase == PRE_SWING){
                d->xfrc_applied[6 * foot_id_right + 4] = ankle_torque;
            }
            else{
                d->xfrc_applied[6 * foot_id_right + 4] = 0.0;
            }


            if(left_phase == INITIAL_CONTACT || left_phase == LOADING_RESPONSE){
                d->xfrc_applied[6 * foot_id_left + 0] = -horizontal_force;
            }
            else if(left_phase == TERMINAL_STANCE || left_phase == PRE_SWING){
                d->xfrc_applied[6 * foot_id_left + 0] = horizontal_force;
            }
            else{
                d->xfrc_applied[6 * foot_id_left + 0] = 0.0;
            }


            if(right_phase == INITIAL_CONTACT || right_phase == LOADING_RESPONSE){
                d->xfrc_applied[6 * foot_id_right + 0] = -horizontal_force;
            }
            else if(right_phase == TERMINAL_STANCE || right_phase == PRE_SWING){
                d->xfrc_applied[6 * foot_id_right + 0] = horizontal_force;
            }
            else{
                d->xfrc_applied[6 * foot_id_right + 0] = 0.0;
            }

            mj_step(m, d);
            steps++;

            for(int j = 0; j < 3; j++){

                int dof_left = m->jnt_dofadr[joint_id[LEFT][j]];
                int dof_right = m->jnt_dofadr[joint_id[RIGHT][j]];

                int qpos_left = m->jnt_qposadr[joint_id[LEFT][j]];
                int qpos_right = m->jnt_qposadr[joint_id[RIGHT][j]];

                // torque
                double tau_left = d->qfrc_actuator[dof_left];
                double tau_right = d->qfrc_actuator[dof_right];

                // angular velocity
                double vel_left = d->qvel[dof_left];
                double vel_right = d->qvel[dof_right];

                double power_left  = fmax(0.0, tau_left * vel_left);
                double power_right = fmax(0.0, tau_right * vel_right);

                live_power[LEFT][j] = power_left;
                live_power[RIGHT][j] = power_right;

                live_angle[LEFT][j] = radtodeg(d->qpos[qpos_left]);
                live_angle[RIGHT][j] = radtodeg(d->qpos[qpos_right]);

                total_power[LEFT][j] += power_left;
                total_power[RIGHT][j] += power_right;
            }
        }

        // render frame
        mjrRect viewport = {0, 0, 0, 0};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);

        mjv_updateScene(m, d, &opt, NULL, &cam, mjCAT_ALL, &scn);
        mjr_render(viewport, &scn, &con);

        // live angles and powers overlay
        ostringstream labels, vals;
        vals << fixed << setprecision(1);

        labels << "Time\n\n"
               << "LEFT Hip\nLEFT Knee\nLEFT Ankle\n\n"
               << "RIGHT Hip\nRIGHT Knee\nRIGHT Ankle";

        vals << d->time << " s\n\n"
             << live_angle[LEFT][0] << " deg | " << live_power[LEFT][0] << " W\n"
             << live_angle[LEFT][1] << " deg | " << live_power[LEFT][1] << " W\n"
             << live_angle[LEFT][2] << " deg | " << live_power[LEFT][2] << " W\n\n"
             << live_angle[RIGHT][0] << " deg | " << live_power[RIGHT][0] << " W\n"
             << live_angle[RIGHT][1] << " deg | " << live_power[RIGHT][1] << " W\n"
             << live_angle[RIGHT][2] << " deg | " << live_power[RIGHT][2] << " W";

        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, labels.str().c_str(), vals.str().c_str(), &con);

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    if(steps > 0){
        for(int i = 0; i < 3; i++){
            avg_power[LEFT][i] = total_power[LEFT][i]/steps;
            avg_power[RIGHT][i] = total_power[RIGHT][i]/steps;
        }

        cout << "Number of steps: " << total_time/1.2 << "\n"
             << "Average Powers:\n"
             << "LEFT Hip " << avg_power[LEFT][0] << "\n"
             << "LEFT Knee " << avg_power[LEFT][1] << "\n"
             << "LEFT Ankle " << avg_power[LEFT][2] << "\n"
             << "RIGHT Hip " << avg_power[RIGHT][0] << "\n"
             << "RIGHT Knee " << avg_power[RIGHT][1] << "\n"
             << "RIGHT Ankle " << avg_power[RIGHT][2] << "\n";
    }

    mjv_freeScene(&scn);
    mjr_freeContext(&con);
    mj_deleteData(d);
    mj_deleteModel(m);
    glfwTerminate();

    return 0;
}