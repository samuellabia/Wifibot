#include <unistd.h>
#include <iostream>
#include <cmath>
#include <cstring>
#include "wifibot.h"
#include <algorithm> 

using namespace std;

Wifibot::Wifibot():
    m_order(),
    m_stop(false),
    m_p_thread_send(NULL),
    m_p_thread_receive(NULL),
    m_socket(),
    m_ir_k(27.86),
    m_ir_v0(0.42),
    m_odometry()
{
    memset(&m_robot_data, 0, sizeof(RobotData));
}

Wifibot::~Wifibot(){
    this->disconnect();
}

void Wifibot::stop(){
    m_order.set_order(0,0);
    cout << "Stop()" << endl;
}

void Wifibot::speed_up(){
    if (m_order.get_order_L()==m_order.get_order_R()) {
        m_order.set_order(m_order.get_order_L()+10,m_order.get_order_R()+10);
    }
    else {
        int moy=(m_order.get_order_R()+m_order.get_order_L())/2;
        m_order.set_order(moy+10,moy+10);
    }
    cout << "UP" << endl;
    cout << "Gauche : " << m_order.get_order_L() << "    Droite : " << m_order.get_order_R() << endl;
}

void Wifibot::speed_down(){
    if (m_order.get_order_L()==m_order.get_order_R()) {
        m_order.set_order(m_order.get_order_L()-10,m_order.get_order_R()-10);
    }
    else {
        int moy=(m_order.get_order_R()+m_order.get_order_L())/2;
        m_order.set_order(moy-10,moy-10);
    }
    cout << "DOWN" << endl;
    cout << "Gauche : " << m_order.get_order_L() << "    Droite : " << m_order.get_order_R() << endl;
}

void Wifibot::turn(int direction){
    cout << "TURN" << endl;
    if (direction==+1) {
        m_order.set_order(m_order.get_order_L()*1.2,m_order.get_order_R()*0.8);
        cout << "Tourne à Droite" << endl;
        cout << "Gauche : " << m_order.get_order_L() << "    Droite : " << m_order.get_order_R() << endl;
    }
    else {
        m_order.set_order(m_order.get_order_L()*0.8,m_order.get_order_R()*1.2);
        cout << "Tourne à Gauche" << endl;
        cout << "Gauche : " << m_order.get_order_L() << "    Droite : " << m_order.get_order_R() << endl;
    }
}

void Wifibot::rotate(int direction){
    cout << "ROTATE" << endl;
    this->stop();
    usleep(1000000);
    if (direction==+1) {
         m_order.set_order(10,-10);
         cout << "Rotation à Droite" << endl;
         cout << "Gauche : " << m_order.get_order_L() << "    Droite : " << m_order.get_order_R() << endl;
    }
    else {
        m_order.set_order(-10,10);
        cout << "Rotation à Gauche" << endl;
        cout << "Gauche : " << m_order.get_order_L() << "    Droite : " << m_order.get_order_R() << endl;
    }
}

double Wifibot::get_ir_distance(unsigned char adc_value) {
    if (adc_value == 0) {
        return -1.0;
    }
    
    // Conversion ADC vers tension (0-255 → 0-3.3V)
    double v = (adc_value / 255.0) * 3.3;
    
    // Équation polynomiale (courbe retenue avec R² = 0,974)
    // Y = 0,4161x⁴ - 5,8225x³ + 31,261x² - 85,154x + 109,01
    double distance = 0.4161 * pow(v, 4) 
                    - 5.8225 * pow(v, 3) 
                    + 31.261 * pow(v, 2) 
                    - 85.154 * v 
                    + 109.01;
    
    // Validation de la plage de mesure
    if (distance < 10.0 || distance > 80.0) {
        return -1.0;
    }
    return distance;
}

// Calibration du capteur IR avec une distance de référence
void Wifibot::calibrate_ir(double measured_distance, unsigned char adc_value) {
    if (adc_value == 0 || measured_distance <= 0) {
        std::cout << "Erreur: valeurs invalides pour calibration" << std::endl;
        return;
    }
    
    double v = (adc_value / 255.0) * 3.3;
    m_ir_k = measured_distance * (v - m_ir_v0);
    
    std::cout << "=== CALIBRATION IR1 ===" << std::endl;
    std::cout << "Distance mesurée: " << measured_distance << " cm" << std::endl;
    std::cout << "Valeur ADC: " << (int)adc_value << std::endl;
    std::cout << "Tension: " << v << " V" << std::endl;
    std::cout << "Nouveau K: " << m_ir_k << std::endl;
    std::cout << "======================" << std::endl;
}

// Thread d'envoi des commandes au robot
void Wifibot::run_send(){
    static int cpt;
    short crc;
    while (m_stop==false) {
        cout << "Thread [send] : " << ++cpt << endl;
        bool speed_ctr=m_order.get_speed_ctr();
        bool sens_right=((m_order.get_order_R() >=0) ? true :false);
        short speed_right=abs(m_order.get_order_R());
        bool sens_left=((m_order.get_order_L() >=0) ? true :false);
        short speed_left=abs(m_order.get_order_L());

        m_output_buf[0]=0xFF;
        m_output_buf[1]=0x07;
        m_output_buf[2]=speed_left & 0xFF;
        m_output_buf[3]=(speed_left >> 8) & 0xFF;
        m_output_buf[4]=speed_right & 0xFF;
        m_output_buf[5]=(speed_right >> 8) & 0xFF;
        m_output_buf[6]=(char)(128*speed_ctr+64*sens_left+32*speed_ctr+16*sens_right+8);

        trame_crc[0]=(unsigned char) m_output_buf[1];
        trame_crc[1]=(unsigned char) m_output_buf[2];
        trame_crc[2]=(unsigned char) m_output_buf[3];
        trame_crc[3]=(unsigned char) m_output_buf[4];
        trame_crc[4]=(unsigned char) m_output_buf[5];
        trame_crc[5]=(unsigned char) m_output_buf[6];

        crc=crc16(trame_crc,6);
        m_output_buf[7] = crc & 0xFF;
        m_output_buf[8] = (crc >> 8) & 0xFF;
    
        m_socket.send(m_output_buf,9);
    
        this_thread::sleep_for(std::chrono::milliseconds(LOOP_TIME));
    }
    cout << "Thread [send] : stop !" << endl << endl;
}

// Thread de réception des données du robot
void Wifibot::run_receive(){
    static int cpt_receive = 0;
    
    while (m_stop == false) {
        m_socket.receive(m_input_buf, 21);
        
        RobotData temp_data;
        
        //Décodage de la vitesse gauche
        temp_data.speed_left = (short)((m_input_buf[1] << 8) + (unsigned char)m_input_buf[0]);
        if (temp_data.speed_left > 32767) {
            temp_data.speed_left = temp_data.speed_left - 65536;
        }
        
         // Données des capteurs et batterie 
        temp_data.battery_level = (unsigned char)m_input_buf[2];
        temp_data.ir1 = (unsigned char)m_input_buf[3];
        temp_data.ir2 = (unsigned char)m_input_buf[4];
        
        temp_data.odometry_left = ((long)((unsigned char)m_input_buf[8]) << 24) + 
                                  ((long)((unsigned char)m_input_buf[7]) << 16) + 
                                  ((long)((unsigned char)m_input_buf[6]) << 8) + 
                                  ((long)((unsigned char)m_input_buf[5]));
        
        // Décodage de la vitesse droite
        temp_data.speed_right = (short)((m_input_buf[10] << 8) + (unsigned char)m_input_buf[9]);
        if (temp_data.speed_right > 32767) {
            temp_data.speed_right = temp_data.speed_right - 65536;
        }
        
        temp_data.ir3 = (unsigned char)m_input_buf[11];
        temp_data.ir4 = (unsigned char)m_input_buf[12];
        
        // Odométrie droite
        temp_data.odometry_right = ((long)((unsigned char)m_input_buf[16]) << 24) + 
                                   ((long)((unsigned char)m_input_buf[15]) << 16) + 
                                   ((long)((unsigned char)m_input_buf[14]) << 8) + 
                                   ((long)((unsigned char)m_input_buf[13]));
        
        temp_data.current = (unsigned char)m_input_buf[17];
        temp_data.version = (unsigned char)m_input_buf[18];

        // CRC 16 bits
        unsigned short received_crc = ((unsigned char)m_input_buf[20] << 8) + (unsigned char)m_input_buf[19];
        

         // Conversion ADC → distance pour les capteurs IR frontaux
        temp_data.ir1_distance = get_ir_distance(temp_data.ir1);
        temp_data.ir2_distance = get_ir_distance(temp_data.ir2);
        
        // Vérification du CRC avant mise à jour des données
        if (verify_crc((unsigned char*)m_input_buf, 19, received_crc)) {
            // Mise à jour de l'odométrie
            m_odometry_mutex.lock();
            m_odometry.update(temp_data.odometry_left, temp_data.odometry_right);
            Position pos = m_odometry.get_position();
            m_odometry_mutex.unlock();
            
            //Mise à jour des données du robot 
            m_data_mutex.lock();
            m_robot_data = temp_data;
            m_data_mutex.unlock();
            
            cout << "Thread [receive] : " << ++cpt_receive 
                 << " | Bat: " << (int)temp_data.battery_level 
                 << " | IR1: " << temp_data.ir1_distance << " cm"
                 << " | X: " << pos.x << "m Y: " << pos.y << "m θ: " << pos.theta*180/M_PI << "°" << endl;
        } else {
            cout << "Thread [receive] : CRC Error!" << endl;
        }
        
        this_thread::sleep_for(std::chrono::milliseconds(LOOP_TIME));
    }
    cout << "Thread [receive] : stop !" << endl << endl;
}

void Wifibot::connect(string ip){
    m_socket.open(ip, PORT);
    cout << "Wifibot connect()" << endl;
    
    if (m_socket.is_open()) {
        m_p_thread_send = new thread([this]() { this->run_send(); });
        m_p_thread_receive = new thread([this]() { this->run_receive(); });
    }
}

void Wifibot::disconnect(){
    m_stop = true;
    
    if (m_p_thread_send) {
        m_p_thread_send->join();
        delete m_p_thread_send;
        m_p_thread_send = NULL;
    }
    
    if (m_p_thread_receive) {
        m_p_thread_receive->join();
        delete m_p_thread_receive;
        m_p_thread_receive = NULL;
    }
    
    m_socket.close();
}

bool Wifibot::verify_crc(unsigned char* data, int length, unsigned short received_crc) {
    unsigned short calculated_crc = crc16(data, length);
    return (calculated_crc == received_crc);
}

short Wifibot::crc16(unsigned char* trame, int longueur){
    unsigned int Crc = 0xFFFF;
    unsigned int Polynome = 0xA001;
    unsigned int CptOctet = 0;
    unsigned int CptBit = 0;
    unsigned int Parity = 0;

    for (CptOctet = 0; CptOctet < longueur; CptOctet++)
    {
        Crc ^= *(trame + CptOctet);

        for (CptBit = 0; CptBit <= 7; CptBit++)
        {
            Parity = Crc;
            Crc >>= 1;
            if (Parity % 2 == true) Crc ^= Polynome;
        }
    }
    return(Crc);
}

RobotData Wifibot::get_robot_data() {
    m_data_mutex.lock();
    RobotData data = m_robot_data;
    m_data_mutex.unlock();
    return data;
}

unsigned char Wifibot::get_battery_level() {
    m_data_mutex.lock();
    unsigned char level = m_robot_data.battery_level;
    m_data_mutex.unlock();
    return level;
}

short Wifibot::get_speed_left() {
    m_data_mutex.lock();
    short speed = m_robot_data.speed_left;
    m_data_mutex.unlock();
    return speed;
}

short Wifibot::get_speed_right() {
    m_data_mutex.lock();
    short speed = m_robot_data.speed_right;
    m_data_mutex.unlock();
    return speed;
}

Position Wifibot::get_position() {
    m_odometry_mutex.lock();
    Position pos = m_odometry.get_position();
    m_odometry_mutex.unlock();
    return pos;
}

void Wifibot::reset_odometry() {
    m_odometry_mutex.lock();
    m_odometry.reset();
    m_odometry_mutex.unlock();
    cout << "Odometry reset!" << endl;
}

void Wifibot::go_forward_distance(double distance)
{
    if (distance <= 0) return;

    reset_odometry();
    
    cout << "Deplacement de " << distance << " metres" << endl;
    cout << "Detection d'obstacles activee (seuil: 20 cm)" << endl;

    double distance_parcourue = 0.0;
    bool obstacle_detected = false;
    const double OBSTACLE_THRESHOLD = 20.0; //seuil de détection
    const int DETECTION_COUNT_THRESHOLD = 3;
    int obstacle_count = 0;
    
    while (!m_stop) {
        m_odometry_mutex.lock();
        Position pos = m_odometry.get_position();
        m_odometry_mutex.unlock();

        distance_parcourue = sqrt(pos.x * pos.x + pos.y * pos.y);

        m_data_mutex.lock();

        //acquisition des distances 
        double ir1_dist = m_robot_data.ir1_distance; 
        double ir2_dist = m_robot_data.ir2_distance;
        unsigned char ir1_raw = m_robot_data.ir1;
        unsigned char ir2_raw = m_robot_data.ir2;
        m_data_mutex.unlock();

        bool obstacle_present = false;
        
        if ((ir1_dist > 0 && ir1_dist < OBSTACLE_THRESHOLD) || 
            (ir2_dist > 0 && ir2_dist < OBSTACLE_THRESHOLD)) {
            obstacle_present = true; //obstacle considéré quand il est à moins de 20cm du robot
        }
        
        //détection par valeur ADC brute: protection supplémentaire à 25cm
        if (ir1_raw > 150 || ir2_raw > 150) { 
            obstacle_present = true;
        }

        if (obstacle_present) {
            obstacle_count++;
        } else {
            obstacle_count = 0;
        }

        // Gestion de l'arrêt et reprise automatique
        if (obstacle_count >= DETECTION_COUNT_THRESHOLD && !obstacle_detected) {
            cout << "Obstacle detecte - arret du robot" << endl;
            if (ir1_dist > 0 && ir1_dist < OBSTACLE_THRESHOLD) {
                cout << "IR1: " << ir1_dist << " cm (ADC: " << (int)ir1_raw << ")" << endl;
            }
            if (ir2_dist > 0 && ir2_dist < OBSTACLE_THRESHOLD) {
                cout << "IR2: " << ir2_dist << " cm (ADC: " << (int)ir2_raw << ")" << endl;
            }
            if (ir1_raw > 150) {
                cout << "IR1 ADC brut: " << (int)ir1_raw << " (objet tres proche)" << endl;
            }
            if (ir2_raw > 150) {
                cout << "IR2 ADC brut: " << (int)ir2_raw << " (objet tres proche)" << endl;
            }
            cout << "En attente du retrait de l'obstacle..." << endl;
            
            m_order.set_order(0, 0);
            obstacle_detected = true;
        }
        else if (obstacle_count == 0 && obstacle_detected) {
            cout << "Obstacle enleve - reprise du deplacement" << endl;
            m_order.set_order(30, 30);
            obstacle_detected = false;
        }
        else if (!obstacle_detected) {
            m_order.set_order(30, 30);
        }

        // Affichage de la progression
        if (!obstacle_detected) {
            cout << "Distance: " << distance_parcourue << " m / " << distance << " m";
            cout << " | IR1: ";
            if (ir1_dist > 0) {
                cout << (int)ir1_dist << "cm";
            } else {
                cout << "ADC=" << (int)ir1_raw;
            }
            cout << " | IR2: ";
            if (ir2_dist > 0) {
                cout << (int)ir2_dist << "cm";
            } else {
                cout << "ADC=" << (int)ir2_raw;
            }
            cout << endl;
        }

        // Vérification de l'atteinte de la distance cible (marge de 5 cm)
        if (distance_parcourue >= (distance - 0.05)) {
            cout << "Distance atteinte" << endl;
            break;
        }

        usleep(100000); // Pause entre chaque itération
    }

    stop();
    
    // Affichage de la position finale
    m_odometry_mutex.lock();
    Position final_pos = m_odometry.get_position();
    m_odometry_mutex.unlock();
    
    cout << "Position finale:" << endl;
    cout << "X: " << final_pos.x << " m" << endl;
    cout << "Y: " << final_pos.y << " m" << endl;
    cout << "Theta: " << (final_pos.theta * 180.0 / M_PI) << " degres" << endl;
    cout << "Distance totale: " << sqrt(final_pos.x*final_pos.x + final_pos.y*final_pos.y) << " m" << endl;
}

void Wifibot::rotate_to_angle(double target_angle) {
    const double ANGLE_TOLERANCE = 0.05; // ~3 degrés
    
    cout << "Rotation vers angle: " << (target_angle * 180.0 / M_PI) << " degres" << endl;
    
    while (!m_stop) {
        m_odometry_mutex.lock();
        Position pos = m_odometry.get_position();
        m_odometry_mutex.unlock();
        
        // Calculer l'erreur d'angle (normalisée entre -π et π)
        double angle_error = target_angle - pos.theta;
        while (angle_error > M_PI) angle_error -= 2.0 * M_PI;
        while (angle_error < -M_PI) angle_error += 2.0 * M_PI;
        
        // Vérifier si l'angle est atteint
        if (fabs(angle_error) < ANGLE_TOLERANCE) {
            cout << "Angle atteint: " << (pos.theta * 180.0 / M_PI) << " degres" << endl;
            break;
        }
    

        // Rotation proportionnelle à l'erreur
    int rotation_speed = (int)(angle_error * 20);
    if (rotation_speed > 30) rotation_speed = 30;
    if (rotation_speed < -30) rotation_speed = -30;
        
        if (angle_error > 0) {
            m_order.set_order(rotation_speed, -rotation_speed);
        } else {
            m_order.set_order(-rotation_speed, rotation_speed);
        }
        
        usleep(100000);
    }
    
    stop();
    usleep(500000);
}

void Wifibot::go_to_position(double target_x, double target_y) {
    if (target_x == 0 && target_y == 0) {
        cout << "Deja a la position cible" << endl;
        return;
    }
    
    reset_odometry();
    
    double angle_to_target = atan2(target_y, target_x);
    double distance_to_target = sqrt(target_x * target_x + target_y * target_y);
    
    cout << "=== DEPLACEMENT VERS POSITION ===" << endl;
    cout << "Cible: X=" << target_x << "m, Y=" << target_y << "m" << endl;
    cout << "Angle requis: " << (angle_to_target * 180.0 / M_PI) << " degres" << endl;
    cout << "Distance: " << distance_to_target << " m" << endl;
    
    rotate_to_angle(angle_to_target);
    go_forward_distance(distance_to_target);
    
    m_odometry_mutex.lock();
    Position final_pos = m_odometry.get_position();
    m_odometry_mutex.unlock();
    
    cout << "=== POSITION FINALE ===" << endl;
    cout << "X: " << final_pos.x << " m (cible: " << target_x << " m)" << endl;
    cout << "Y: " << final_pos.y << " m (cible: " << target_y << " m)" << endl;
    double erreur = sqrt(pow(final_pos.x - target_x, 2) + pow(final_pos.y - target_y, 2));
    cout << "Erreur: " << erreur << " m" << endl;
}
