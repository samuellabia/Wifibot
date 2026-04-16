#include "gui.h"
#include <sstream>
#include <iomanip>
#include <glibmm/main.h>
#include <gtkmm/grid.h>

Gui::Gui():
    m_robot(),
    m_bouton_1("Connexion"),
    m_bouton_up(),
    m_bouton_down(),
    m_bouton_stop(),
    m_bouton_left(),
    m_bouton_right(),
    m_bouton_rot_l(),
    m_bouton_rot_r(),
    m_entree_1(),
    titre("WIFIBOT CONTROL"),
    fin("COPYRIGHT 2023"),
    label_battery("Batterie:"),
    label_speed_left("Vitesse G:"),
    label_speed_right("Vitesse D:"),
    label_ir1("IR1:"),
    label_ir2("IR2:"),
    label_calib_distance("Distance (cm):"),
    bouton_calibrer("Calibrer IR1"),
    label_position_x("Position X:"),
    label_position_y("Position Y:"),
    label_position_theta("Angle θ:"),
    bouton_reset_odom("Reset Odom"),
    label_distance_go("Distance (m):"),
    bouton_go_distance("GO"),
    //Calibration(x,Y)
    label_target_x("X cible (m):"),
label_target_y("Y cible (m):"),
bouton_go_xy("GO (X,Y)")

{
    // CONTENEURS
    Gtk::HBox* m_hbox_1 = Gtk::manage(new Gtk::HBox(false, 20));
    Gtk::HBox* m_hbox_2 = Gtk::manage(new Gtk::HBox(false, 20));
    Gtk::HBox* m_hbox_debut = Gtk::manage(new Gtk::HBox(false, 20));
    Gtk::HBox* m_hbox_fin = Gtk::manage(new Gtk::HBox(false, 20));

    Gtk::VBox* m_vbox = Gtk::manage(new Gtk::VBox(false, 30));
    Gtk::Table* tableau = Gtk::manage(new Gtk::Table(3, 3));

    // GRILLE POUR LES DONNÉES
    Gtk::Grid* grid_data = Gtk::manage(new Gtk::Grid());
    grid_data->set_row_spacing(8);
    grid_data->set_column_spacing(10);

    // Images
    Gtk::Image* image_1 = Gtk::manage(new Gtk::Image("images/robot.png"));
    Gtk::Image* avant   = Gtk::manage(new Gtk::Image("images/icon_up.png"));
    Gtk::Image* arriere = Gtk::manage(new Gtk::Image("images/icon_down.png"));
    Gtk::Image* gauche  = Gtk::manage(new Gtk::Image("images/icon_left.png"));
    Gtk::Image* droite  = Gtk::manage(new Gtk::Image("images/icon_right.png"));
    Gtk::Image* rot_g   = Gtk::manage(new Gtk::Image("images/icon_rot_left.png"));
    Gtk::Image* rot_d   = Gtk::manage(new Gtk::Image("images/icon_rot_right.png"));
    Gtk::Image* stop    = Gtk::manage(new Gtk::Image("images/stop.png"));

    m_bouton_up.set_image(*avant);
    m_bouton_down.set_image(*arriere);
    m_bouton_left.set_image(*gauche);
    m_bouton_right.set_image(*droite);
    m_bouton_rot_l.set_image(*rot_g);
    m_bouton_rot_r.set_image(*rot_d);
    m_bouton_stop.set_image(*stop);

    // TABLEAU DES COMMANDES
    tableau->attach(m_bouton_up,     1, 2, 0, 1);
    tableau->attach(m_bouton_down,   1, 2, 2, 3);
    tableau->attach(m_bouton_left,   0, 1, 1, 2);
    tableau->attach(m_bouton_right,  2, 3, 1, 2);
    tableau->attach(m_bouton_rot_l,  0, 1, 2, 3);
    tableau->attach(m_bouton_rot_r,  2, 3, 2, 3);
    tableau->attach(m_bouton_stop,   1, 2, 1, 2);

    // CONFIG FENÊTRE
    set_title("Projet Wifibot");
    set_position(Gtk::WIN_POS_CENTER);
    resize(800, 550);
    set_resizable(false);

    m_entree_1.set_text("192.168.1.106");

    // CONFIG DES ENTRIES
    entry_battery.set_editable(false);
    entry_speed_left.set_editable(false);
    entry_speed_right.set_editable(false);
    entry_ir1.set_editable(false);
    entry_ir2.set_editable(false);
    entry_position_x.set_editable(false);
    entry_position_y.set_editable(false);
    entry_position_theta.set_editable(false);
    
    entry_calib_distance.set_text("30");
    entry_calib_distance.set_width_chars(6);
    entry_distance_go.set_text("2");
    entry_distance_go.set_width_chars(5);

    progress_battery.set_fraction(0.0);
    progress_battery.set_text("0%");

    //calibration (X,Y)
    entry_target_x.set_text("2.0");
entry_target_x.set_width_chars(5);
entry_target_y.set_text("3.0");
entry_target_y.set_width_chars(5);


    // ========================================
    // AJOUT DANS LA GRILLE - ORDRE CORRECT
    // ========================================
    int row = 0;
    
    // Ligne 0: Batterie
    grid_data->attach(label_battery,       0, row, 1, 1);
    grid_data->attach(entry_battery,       1, row, 1, 1);
    grid_data->attach(progress_battery,    2, row, 1, 1);
    
    row++; // row = 1
    // Ligne 1: Vitesse G
    grid_data->attach(label_speed_left,    0, row, 1, 1);
    grid_data->attach(entry_speed_left,    1, row, 1, 1);

    row++; // row = 2
    // Ligne 2: Vitesse D
    grid_data->attach(label_speed_right,   0, row, 1, 1);
    grid_data->attach(entry_speed_right,   1, row, 1, 1);

    row++; // row = 3
    // Ligne 3: IR1
    grid_data->attach(label_ir1,           0, row, 1, 1);
    grid_data->attach(entry_ir1,           1, row, 1, 1);

    row++; // row = 4
    // Ligne 4: IR2
    grid_data->attach(label_ir2,           0, row, 1, 1);
    grid_data->attach(entry_ir2,           1, row, 1, 1);

    row++; // row = 5
    // Ligne 5: Calibration IR
    grid_data->attach(label_calib_distance, 0, row, 1, 1);
    grid_data->attach(entry_calib_distance, 1, row, 1, 1);
    grid_data->attach(bouton_calibrer,      2, row, 1, 1);

    row++; // row = 6
    // Ligne 6: Position X
    grid_data->attach(label_position_x,     0, row, 1, 1);
    grid_data->attach(entry_position_x,     1, row, 1, 1);

    row++; // row = 7
    // Ligne 7: Position Y
    grid_data->attach(label_position_y,     0, row, 1, 1);
    grid_data->attach(entry_position_y,     1, row, 1, 1);

    row++; // row = 8
    // Ligne 8: Angle θ + Reset Odom
    grid_data->attach(label_position_theta, 0, row, 1, 1);
    grid_data->attach(entry_position_theta, 1, row, 1, 1);
    grid_data->attach(bouton_reset_odom,    2, row, 1, 1);

    row++; // row = 9
    // Ligne 9: Distance GO (EN BAS)
    grid_data->attach(label_distance_go,   0, row, 1, 1);
    grid_data->attach(entry_distance_go,   1, row, 1, 1);
    grid_data->attach(bouton_go_distance,  2, row, 1, 1);

    row++; // row = 10
// Ligne 10: X cible
grid_data->attach(label_target_x,      0, row, 1, 1);
grid_data->attach(entry_target_x,      1, row, 1, 1);

row++; // row = 11
// Ligne 11: Y cible + Bouton GO(X,Y)
grid_data->attach(label_target_y,      0, row, 1, 1);
grid_data->attach(entry_target_y,      1, row, 1, 1);
grid_data->attach(bouton_go_xy,        2, row, 1, 1);


    // ASSEMBLAGE FINAL
    m_hbox_1->pack_start(m_entree_1);
    m_hbox_1->pack_start(m_bouton_1);

    m_hbox_debut->pack_start(titre);
    m_hbox_fin->pack_start(fin);

    m_vbox->add(*m_hbox_debut);
    m_vbox->add(*m_hbox_1);

    m_hbox_2->pack_start(*image_1);
    m_hbox_2->pack_start(*tableau);
    m_hbox_2->pack_start(*grid_data);

    m_vbox->add(*m_hbox_2);
    m_vbox->add(*m_hbox_fin);

    add(*m_vbox);
    show_all();

    // SIGNAUX
    m_bouton_1.signal_clicked().connect([this]() {
        m_robot.connect(m_entree_1.get_text());
        std::cout << "Connexion Wifibot" << std::endl;
    });

    m_bouton_up.signal_clicked().connect([this]() { m_robot.speed_up(); });
    m_bouton_down.signal_clicked().connect([this]() { m_robot.speed_down(); });
    m_bouton_left.signal_clicked().connect([this]() { m_robot.turn(-1); });
    m_bouton_right.signal_clicked().connect([this]() { m_robot.turn(+1); });
    m_bouton_rot_l.signal_clicked().connect([this]() { m_robot.rotate(-1); });
    m_bouton_rot_r.signal_clicked().connect([this]() { m_robot.rotate(+1); });
    m_bouton_stop.signal_clicked().connect([this]() { m_robot.stop(); });

    bouton_calibrer.signal_clicked().connect(
        sigc::mem_fun(*this, &Gui::on_calibrate_clicked)
    );

    bouton_reset_odom.signal_clicked().connect([this]() {
        m_robot.reset_odometry();
        std::cout << "✓ Odométrie réinitialisée" << std::endl;
    });

    // SIGNAL GO DISTANCE
    bouton_go_distance.signal_clicked().connect([this]() {
        try {
            double distance = std::stod(entry_distance_go.get_text());
            
            if (distance <= 0) {
                std::cout << "⚠ Distance invalide!" << std::endl;
                return;
            }
            
            m_robot.go_forward_distance(distance);
            std::cout << "→ Déplacement demandé : " << distance << " m" << std::endl;
            
        } catch (...) {
            std::cout << "⚠ Valeur de distance invalide" << std::endl;
        }
    });

    // SIGNAL GO POSITION (X,Y)
bouton_go_xy.signal_clicked().connect([this]() {
    try {
        double target_x = std::stod(entry_target_x.get_text());
        double target_y = std::stod(entry_target_y.get_text());
        
        if (target_x == 0 && target_y == 0) {
            std::cout << "⚠ Position invalide (0,0)!" << std::endl;
            return;
        }
        
        std::cout << "→ Déplacement vers X=" << target_x 
                  << "m, Y=" << target_y << "m" << std::endl;
        
        m_robot.go_to_position(target_x, target_y);
        
    } catch (...) {
        std::cout << "⚠ Valeurs X ou Y invalides" << std::endl;
    }
});


    // TIMER
    Glib::signal_timeout().connect(sigc::mem_fun(*this, &Gui::time_out), 400);
}

Gui::~Gui() {
    m_robot.disconnect();
}

bool Gui::time_out() {
    RobotData data = m_robot.get_robot_data();

    entry_battery.set_text(std::to_string((int)data.battery_level));

    double percentage = ((double)data.battery_level - 200.0) / 55.0;
    if (percentage < 0.0) percentage = 0.0;
    if (percentage > 1.0) percentage = 1.0;

    progress_battery.set_fraction(percentage);
    progress_battery.set_text(std::to_string((int)(percentage * 100)) + "%");

    entry_speed_left.set_text(std::to_string(data.speed_left));
    entry_speed_right.set_text(std::to_string(data.speed_right));

    if (data.ir1_distance > 0) {
        entry_ir1.set_text(std::to_string((int)data.ir1_distance) + " cm");
    } else {
        entry_ir1.set_text("Hors portée");
    }
    
    if (data.ir2_distance > 0) {
        entry_ir2.set_text(std::to_string((int)data.ir2_distance) + " cm");
    } else {
        entry_ir2.set_text("Hors portée");
    }

    // Afficher l'odométrie
    Position pos = m_robot.get_position();
    
    std::ostringstream oss_x, oss_y, oss_theta;
    oss_x << std::fixed << std::setprecision(3) << pos.x << " m";
    oss_y << std::fixed << std::setprecision(3) << pos.y << " m";
    oss_theta << std::fixed << std::setprecision(1) << (pos.theta * 180.0 / M_PI) << "°";
    
    entry_position_x.set_text(oss_x.str());
    entry_position_y.set_text(oss_y.str());
    entry_position_theta.set_text(oss_theta.str());

    return true;
}

void Gui::on_calibrate_clicked() {
    try {
        double distance = std::stod(entry_calib_distance.get_text());
        
        if (distance <= 0 || distance > 80) {
            std::cout << "⚠ Distance invalide! Entrez une valeur entre 10 et 80 cm." << std::endl;
            return;
        }

        RobotData data = m_robot.get_robot_data();
        unsigned char adc_value = data.ir1;
        
        if (adc_value == 0) {
            std::cout << "⚠ Erreur: Aucune donnée IR reçue. Vérifiez la connexion." << std::endl;
            return;
        }

        m_robot.calibrate_ir(distance, adc_value);
        std::cout << "✓ Calibration effectuée avec succès !" << std::endl;
        
    } catch (const std::exception& e) {
        std::cout << "⚠ Erreur de calibration: " << e.what() << std::endl;
    }
}