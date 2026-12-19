#ifndef EOM_SOLVER_HPP
#define EOM_SOLVER_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace Physics {

struct StateVector {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();        // Inertial NED/ENU position [m]
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();        // Inertial velocity [m/s]
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity(); // Body-to-inertial quaternion (w, x, y, z)
    Eigen::Vector3d body_rates = Eigen::Vector3d::Zero();      // Body angular rates [p, q, r] [rad/s]
};

struct MassProperties {
    double mass = 50.0;                                        // Total mass [kg]
    double dry_mass = 25.0;                                    // Empty/dry mass [kg]
    double propellant_mass = 25.0;                             // Remaining propellant [kg]
    double initial_propellant_mass = 25.0;                     // Initial propellant [kg]
    Eigen::Vector3d cg_position = Eigen::Vector3d::Zero();     // Center of gravity in body frame [m]
    Eigen::Vector3d cg_empty = Eigen::Vector3d::Zero();        // Dry CG [m]
    Eigen::Vector3d cg_full = Eigen::Vector3d::Zero();         // Full CG [m]
    double ixx = 2.5;                                          // Roll moment of inertia [kg*m^2]
    double iyy = 45.0;                                         // Pitch moment of inertia [kg*m^2]
    double izz = 45.0;                                         // Yaw moment of inertia [kg*m^2]
    double ixz = 0.0;                                          // Product of inertia Ixz [kg*m^2]
};

class EomSolver {
public:
    EomSolver(double mass, const Eigen::Matrix3d& inertia_tensor);
    ~EomSolver() = default;

    // Fixed-step 4th-Order Runge-Kutta (RK4) 6-DoF rigid-body integrator
    // with quaternion kinematics: q_dot = 0.5 * Omega(omega) * q
    void step(StateVector& state,
              const Eigen::Vector3d& forces_body,
              const Eigen::Vector3d& moments_body,
              double dt);

    // Update mass and full inertia tensor (supports Ixx, Iyy, Izz, Ixz cross-coupling)
    void update_mass_and_inertia(double new_mass, const Eigen::Matrix3d& new_inertia);

    // Update propellant burn during boost phase, shifting mass, CG, and inertia tensor
    void configure_propellant(double dry_mass,
                              double propellant_mass,
                              const Eigen::Vector3d& cg_empty,
                              const Eigen::Vector3d& cg_full,
                              const Eigen::Matrix3d& empty_inertia,
                              const Eigen::Matrix3d& full_inertia);

    // Burn propellant mass over step dt (returns mass burned [kg])
    double consume_propellant(double mass_flow_rate, double dt);

    // Stage separation transient kick (e.g., spring push-off or ullage motors)
    void apply_stage_separation_impulse(StateVector& state, double separation_delta_v);

    // Extract Euler angles (roll, pitch, yaw) [rad] safely (handles +/-90 deg pitch)
    static Eigen::Vector3d quaternion_to_euler(const Eigen::Quaterniond& q);

    // Construct quaternion derivative matrix product: 0.5 * Omega(omega) * q
    static Eigen::Vector4d quaternion_derivative(const Eigen::Quaterniond& q,
                                                 const Eigen::Vector3d& omega_body);

    // Accessors
    double mass() const { return mass_; }
    const Eigen::Matrix3d& inertia_tensor() const { return inertia_tensor_; }
    const Eigen::Vector3d& cg_position() const { return cg_position_; }
    double propellant_remaining() const { return propellant_mass_; }

private:
    struct StateDerivative {
        Eigen::Vector3d pos_dot;
        Eigen::Vector3d vel_dot;
        Eigen::Vector4d quat_dot; // [w, x, y, z]
        Eigen::Vector3d omega_dot;
    };

    StateDerivative compute_derivatives(const StateVector& s,
                                        const Eigen::Vector3d& forces_body,
                                        const Eigen::Vector3d& moments_body) const;

    static StateVector apply_derivative(const StateVector& base,
                                        const StateDerivative& k,
                                        double scale);

    double mass_;
    double dry_mass_;
    double propellant_mass_;
    double initial_propellant_mass_;
    Eigen::Vector3d cg_position_;
    Eigen::Vector3d cg_empty_;
    Eigen::Vector3d cg_full_;
    Eigen::Matrix3d empty_inertia_;
    Eigen::Matrix3d full_inertia_;
    Eigen::Matrix3d inertia_tensor_;
    Eigen::Matrix3d inv_inertia_tensor_;
    bool propellant_configured_;
};

} // namespace Physics

#endif // EOM_SOLVER_HPP
