#pragma once
#include <thread>
#include <mutex>
#include "order.h"
#include "socket.h"
#include "odometry.h"  // ← NOUVEAU

#define LOOP_TIME 200
#define PORT 15020

// Structure pour stocker les données reçues
struct RobotData {
    short speed_left;
    short speed_right;
    unsigned char battery_level;
    unsigned char ir1;          // Valeur ADC brute
    unsigned char ir2;
    unsigned char ir3;
    unsigned char ir4;
    double ir1_distance;        // Distance en cm (calculée)
    double ir2_distance;        // Distance en cm (calculée)
    long odometry_left;
    long odometry_right;
    unsigned char current;
    unsigned char version;
};

class Wifibot {
private:
    Order m_order;
    std::thread* m_p_thread_send;
    std::thread* m_p_thread_receive;
    bool m_stop;
    Socket_TCP m_socket;
    char m_output_buf[9];
    unsigned char trame_crc[6];
    char m_input_buf[21];
    
    RobotData m_robot_data;
    std::mutex m_data_mutex;
    
    // Paramètres de calibration IR
    double m_ir_k;
    double m_ir_v0;
    
    // ← NOUVEAU: Odométrie
    Odometry m_odometry;
    std::mutex m_odometry_mutex;

public:
    Wifibot();
    ~Wifibot();
    void stop();
    void speed_up();
    void speed_down();
    void turn(int direction);
    void rotate(int direction);
    void connect(std::string ip);
    void disconnect();
    void rotate_to_angle(double target_angle);
    void go_to_position(double target_x, double target_y);


    
    // Accesseurs pour les données
    RobotData get_robot_data();
    unsigned char get_battery_level();
    short get_speed_left();
    short get_speed_right();
    
    // Fonctions IR
    double get_ir_distance(unsigned char adc_value);
    void calibrate_ir(double measured_distance, unsigned char adc_value);

    // Déplacement en distance (odométrie)
    void go_forward_distance(double distance);

    
    // ← NOUVEAU: Fonctions odométrie
    Position get_position();
    void reset_odometry();

private:    
    void run_send();
    void run_receive();
    short crc16(unsigned char*, int);
    bool verify_crc(unsigned char* data, int length, unsigned short received_crc);
};