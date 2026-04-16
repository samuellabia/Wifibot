#pragma once
#include "wifibot.h"
#include <gtkmm/window.h>
#include <gtkmm/button.h>
#include <gtkmm/frame.h>
#include <gtkmm/box.h>
#include <gtkmm/entry.h>
#include <gtkmm/table.h>
#include <gtkmm/label.h>
#include <gtkmm/progressbar.h>
#include <iostream>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

class Gui : public Gtk::Window 
{
private:
    Wifibot m_robot;
    Gtk::Button m_bouton_1;
    Gtk::Button m_bouton_up;
    Gtk::Button m_bouton_down;
    Gtk::Button m_bouton_stop;
    Gtk::Button m_bouton_left;
    Gtk::Button m_bouton_right;
    Gtk::Button m_bouton_rot_l;
    Gtk::Button m_bouton_rot_r;
    Gtk::Entry m_entree_1;
    Gtk::Label titre;
    Gtk::Label fin;

    //Pour la calibration (X,Y)
Gtk::Label label_target_x;
Gtk::Label label_target_y;
Gtk::Entry entry_target_x;
Gtk::Entry entry_target_y;
Gtk::Button bouton_go_xy;

    
    // Widgets pour afficher les données
    Gtk::Label label_battery;
    Gtk::Entry entry_battery;
    Gtk::ProgressBar progress_battery;
    
    Gtk::Label label_speed_left;
    Gtk::Entry entry_speed_left;
    
    Gtk::Label label_speed_right;
    Gtk::Entry entry_speed_right;
    
    Gtk::Label label_ir1;
    Gtk::Entry entry_ir1;
    
    Gtk::Label label_ir2;
    Gtk::Entry entry_ir2;

    // Widgets pour la calibration
    Gtk::Label label_calib_distance;
    Gtk::Entry entry_calib_distance;
    Gtk::Button bouton_calibrer;

    // NOUVEAU: Widgets pour l'odométrie
    Gtk::Label label_position_x;
    Gtk::Entry entry_position_x;
    Gtk::Label label_position_y;
    Gtk::Entry entry_position_y;
    Gtk::Label label_position_theta;
    Gtk::Entry entry_position_theta;
    Gtk::Button bouton_reset_odom;

        // ← NOUVEAU : déplacement en distance
    Gtk::Label label_distance_go;
    Gtk::Entry entry_distance_go;
    Gtk::Button bouton_go_distance;


public:
    Gui();
    ~Gui();
    
private:
    bool time_out();
    void on_calibrate_clicked();
};


