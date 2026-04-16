#include "odometry.h"
#include <iostream>
#include <cmath>

Odometry::Odometry()
    : m_position{0.0, 0.0, 0.0},
      m_last_left_ticks(0),
      m_last_right_ticks(0),
      m_initialized(false)
{
}

void Odometry::update(long left_ticks, long right_ticks)
{
     // Première initialisation: enregistrer les valeurs sans calculer de déplacement
    if (!m_initialized) {
        m_last_left_ticks = left_ticks;
        m_last_right_ticks = right_ticks;
        m_initialized = true;
        return;
    }

    // Calcul du nombre de tics écoulés depuis la dernière mise à jour
    long delta_left  = left_ticks  - m_last_left_ticks;
    long delta_right = right_ticks - m_last_right_ticks;


     // Conversion des tics en distance parcourue (mètres)
    // METERS_PER_TICK = circonférence_roue / tics_par_tour
    double distance_left  = delta_left  * METERS_PER_TICK;
    double distance_right = delta_right * METERS_PER_TICK;


    // Distance parcourue par le centre du robot (moyenne des deux roues)
    double distance_center = (distance_left + distance_right) / 2.0;

    // Variation d'angle (rotation du robot)
    // WHEEL_BASE = entraxe entre les roues (≈ 0.32m pour Wifibot)
    double delta_theta = (distance_right - distance_left) / WHEEL_BASE;

    double theta_mid = m_position.theta + delta_theta / 2.0;

    m_position.x += distance_center * std::cos(theta_mid);
    m_position.y += distance_center * std::sin(theta_mid);
    m_position.theta += delta_theta;

    m_position.theta = normalize_angle(m_position.theta);

    m_last_left_ticks = left_ticks;
    m_last_right_ticks = right_ticks;
}

/*Remet la position à zéro et réinitialise le système La prochaine mise à jour sera considérée comme une initialisation*/
void Odometry::reset()
{
    m_position = {0.0, 0.0, 0.0};
    m_initialized = false;
}

//Permet de repositionner le robot à une pose connue (recalibrage)
void Odometry::reset(double x, double y, double theta)
{
    m_position = {x, y, theta};
    m_initialized = false;
}


//retourne la structure Position contenant x (m), y (m) et theta (rad)
Position Odometry::get_position() const
{
    return m_position;
}

double Odometry::normalize_angle(double angle)
{
    while (angle > M_PI)  angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}
