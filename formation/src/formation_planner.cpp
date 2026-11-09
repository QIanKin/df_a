#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <random>
#include <stdexcept>
#include "poly_traj_utils.hpp"
#include "lbfgs.hpp"

using Vector = Eigen::Vector3d;
using Matrix = Eigen::MatrixXd;

struct Box { Vector lower, upper; };

// Euclidean signed distance to a solid axis-aligned box and its position gradient.
double boxDistance(const Vector &position, const Box &box, Vector &gradient)
{
    Vector nearest = position.cwiseMax(box.lower).cwiseMin(box.upper);
    Vector difference = position - nearest;
    double distance = difference.norm();
    if (distance > 1e-12) {
        gradient = difference / distance;
        return distance;
    }
    double minimum = std::numeric_limits<double>::infinity();
    gradient.setZero();
    for (int axis = 0; axis < 3; ++axis) {
        for (int side = 0; side < 2; ++side) {
            double gap = side ? box.upper(axis) - position(axis)
                              : position(axis) - box.lower(axis);
            if (gap < minimum) {
                minimum = gap;
                gradient.setZero();
                gradient(axis) = side ? 1.0 : -1.0;
            }
        }
    }
    return -minimum;
}

class FormationProblem {
public:
    int pieces = 0, samples = 16;
    double radius = 0.25, separation = 0.7, max_velocity = 2.0, max_acceleration = 2.0;
    double time_weight = 2.0, formation_weight = 20.0, anchor_weight = 0.5;
    double safety_weight = 10000.0, feasibility_weight = 100.0;
    std::array<Matrix, 3> guides, normals;
    std::array<poly_traj::MinJerkOpt, 3> minco;
    std::vector<Box> obstacles;
    std::map<std::pair<int, int>, std::vector<size_t>> obstacleBins;

    void indexObstacles()
    {
        obstacleBins.clear();
        const double margin = radius+0.10;
        for (size_t i=0; i<obstacles.size(); ++i) {
            const Box &box = obstacles[i];
            for (int x=std::floor(box.lower.x()-margin); x<=std::floor(box.upper.x()+margin); ++x)
                for (int y=std::floor(box.lower.y()-margin); y<=std::floor(box.upper.y()+margin); ++y)
                    obstacleBins[{x,y}].push_back(i);
        }
    }
    int evaluations = 0;

    int spatialSize() const { return 3 * (pieces - 1); }
    int variableSize() const { return spatialSize() + pieces; }

    void load(const std::string &directory)
    {
        std::ifstream settings(directory + "/settings.txt");
        if (!(settings >> pieces >> radius >> separation >> max_velocity >> max_acceleration)
            || pieces < 2 || pieces > 500 || radius <= 0 || separation <= 0
            || max_velocity <= 0 || max_acceleration <= 0)
            throw std::runtime_error("Invalid settings.txt");
        std::ifstream guide_file(directory + "/guides.txt");
        for (int drone = 0; drone < 3; ++drone) {
            guides[drone].resize(3, pieces + 1);
            normals[drone].resize(3, pieces - 1);
            for (int node = 0; node <= pieces; ++node)
                for (int axis = 0; axis < 3; ++axis)
                    if (!(guide_file >> guides[drone](axis, node)))
                        throw std::runtime_error("Invalid guides.txt");
            if (!guides[drone].allFinite()) throw std::runtime_error("Nonfinite guide");
            for (int node = 1; node < pieces; ++node) {
                Vector tangent = guides[drone].col(node + 1) - guides[drone].col(node - 1);
                tangent.z() = 0;
                if (tangent.norm() < 1e-9) throw std::runtime_error("Degenerate guide tangent");
                tangent.normalize();
                normals[drone].col(node - 1) = Vector(-tangent.y(), tangent.x(), 0);
            }
            Eigen::Matrix3d start = Eigen::Matrix3d::Zero(), end = start;
            start.col(0) = guides[drone].col(0);
            end.col(0) = guides[drone].col(pieces);
            minco[drone].reset(start, end, pieces);
        }
        std::ifstream boxes(directory + "/boxes.txt");
        Box box;
        while (boxes >> box.lower.x() >> box.lower.y() >> box.lower.z()
                     >> box.upper.x() >> box.upper.y() >> box.upper.z()) {
            if (!box.lower.allFinite() || !box.upper.allFinite()
                || (box.upper.array() <= box.lower.array()).any())
                throw std::runtime_error("Invalid obstacle box");
            obstacles.push_back(box);
        }
        if (!boxes.eof()) throw std::runtime_error("Invalid boxes.txt");
    }

    static double duration(double virtual_time, double &derivative)
    {
        if (virtual_time > 0) {
            derivative = virtual_time + 1;
            return 0.5 * virtual_time * virtual_time + virtual_time + 1;
        }
        double denominator = 0.5 * virtual_time * virtual_time - virtual_time + 1;
        derivative = (1 - virtual_time) / (denominator * denominator);
        return 1 / denominator;
    }

    double evaluate(const double *variables, double *gradient)
    {
        ++evaluations;
        std::fill(gradient, gradient + variableSize(), 0.0);
        Eigen::VectorXd times(pieces), time_derivatives(pieces);
        for (int segment = 0; segment < pieces; ++segment)
            times(segment) = duration(variables[spatialSize() + segment], time_derivatives(segment));
        std::array<Eigen::VectorXd, 3> time_gradients;
        double cost = time_weight * times.sum();
        for (int drone = 0; drone < 3; ++drone) {
            Matrix points = guides[drone].middleCols(1, pieces - 1);
            for (int node = 0; node < pieces - 1; ++node)
                points.col(node) += normals[drone].col(node) * variables[drone * (pieces - 1) + node];
            minco[drone].generate(points, times);
            time_gradients[drone].resize(pieces);
            double jerk_cost = 0;
            minco[drone].initGradCost(time_gradients[drone], jerk_cost);
            cost += jerk_cost;
        }

        for (int segment = 0; segment < pieces; ++segment) {
            for (int sample = 0; sample <= samples; ++sample) {
                double alpha = static_cast<double>(sample) / samples;
                double t = alpha * times(segment);
                double t2 = t*t, t3 = t2*t, t4 = t3*t, t5 = t4*t;
                Eigen::Matrix<double,6,1> basis, first, second, third;
                basis << 1, t, t2, t3, t4, t5;
                first << 0, 1, 2*t, 3*t2, 4*t3, 5*t4;
                second << 0, 0, 2, 6*t, 12*t2, 20*t3;
                third << 0, 0, 0, 6, 24*t, 60*t2;
                double quadrature = ((sample == 0 || sample == samples) ? 0.5 : 1.0) / samples;
                double weight = quadrature * times(segment);
                std::array<Vector,3> position, velocity, acceleration, jerk, reference;
                std::array<Vector,3> position_grad, velocity_grad, acceleration_grad;
                double sample_cost = 0;
                for (int drone = 0; drone < 3; ++drone) {
                    auto coefficients = minco[drone].get_b().block<6,3>(6*segment, 0);
                    position[drone] = coefficients.transpose() * basis;
                    velocity[drone] = coefficients.transpose() * first;
                    acceleration[drone] = coefficients.transpose() * second;
                    jerk[drone] = coefficients.transpose() * third;
                    reference[drone] = (1-alpha)*guides[drone].col(segment) + alpha*guides[drone].col(segment+1);
                    position_grad[drone].setZero(); velocity_grad[drone].setZero(); acceleration_grad[drone].setZero();
                    Vector error = position[drone] - reference[drone];
                    sample_cost += anchor_weight * error.squaredNorm();
                    position_grad[drone] += 2*anchor_weight*error;
                    auto bin = obstacleBins.find({static_cast<int>(std::floor(position[drone].x())),
                                                  static_cast<int>(std::floor(position[drone].y()))});
                    if (bin != obstacleBins.end()) for (size_t index : bin->second) {
                        const Box &box = obstacles[index];
                        Vector direction;
                        double gap = radius + 0.10 - boxDistance(position[drone], box, direction);
                        if (gap > 0) {
                            sample_cost += safety_weight*gap*gap*gap;
                            position_grad[drone] -= 3*safety_weight*gap*gap*direction;
                        }
                    }
                    double speed_target = std::max(0.01, max_velocity-0.05);
                    double speed_gap = velocity[drone].squaredNorm() - speed_target*speed_target;
                    if (speed_gap > 0) {
                        sample_cost += feasibility_weight*speed_gap*speed_gap*speed_gap;
                        velocity_grad[drone] += 6*feasibility_weight*speed_gap*speed_gap*velocity[drone];
                    }
                    double acceleration_target = std::max(0.01, max_acceleration-0.05);
                    double acceleration_gap = acceleration[drone].squaredNorm() - acceleration_target*acceleration_target;
                    if (acceleration_gap > 0) {
                        sample_cost += feasibility_weight*acceleration_gap*acceleration_gap*acceleration_gap;
                        acceleration_grad[drone] += 6*feasibility_weight*acceleration_gap*acceleration_gap*acceleration[drone];
                    }
                }
                for (int a = 0; a < 3; ++a) for (int b = a+1; b < 3; ++b) {
                    Vector relative = position[a] - position[b];
                    Vector error = relative - (reference[a] - reference[b]);
                    sample_cost += formation_weight*error.squaredNorm();
                    Vector pair_gradient = 2*formation_weight*error;
                    double safe_distance = separation + 0.10;
                    double gap = safe_distance*safe_distance - relative.squaredNorm();
                    if (gap > 0) {
                        sample_cost += safety_weight*gap*gap*gap;
                        pair_gradient -= 6*safety_weight*gap*gap*relative;
                    }
                    position_grad[a] += pair_gradient;
                    position_grad[b] -= pair_gradient;
                }
                cost += weight*sample_cost;
                // Shared segment time changes sampling positions and quadrature weight.
                time_gradients[0](segment) += quadrature*sample_cost;
                for (int drone = 0; drone < 3; ++drone) {
                    minco[drone].get_gdC().block<6,3>(6*segment,0) += weight*(
                        basis*position_grad[drone].transpose() + first*velocity_grad[drone].transpose()
                        + second*acceleration_grad[drone].transpose());
                    time_gradients[drone](segment) += weight*alpha*(
                        position_grad[drone].dot(velocity[drone])
                        + velocity_grad[drone].dot(acceleration[drone])
                        + acceleration_grad[drone].dot(jerk[drone]));
                }
            }
        }
        Eigen::VectorXd common_time_gradient = Eigen::VectorXd::Constant(pieces, time_weight);
        for (int drone = 0; drone < 3; ++drone) {
            Matrix point_gradient(3,pieces-1);
            minco[drone].getGrad2TP(time_gradients[drone], point_gradient);
            common_time_gradient += time_gradients[drone];
            for (int node = 0; node < pieces-1; ++node)
                gradient[drone*(pieces-1)+node] = normals[drone].col(node).dot(point_gradient.col(node));
        }
        for (int segment = 0; segment < pieces; ++segment)
            gradient[spatialSize()+segment] = common_time_gradient(segment)*time_derivatives(segment);
        return cost;
    }

    static double callback(void *context, const double *x, double *gradient, int)
    { return static_cast<FormationProblem*>(context)->evaluate(x, gradient); }

    void exportTrajectory(const std::string &directory, const Eigen::VectorXd &x)
    {
        Eigen::VectorXd gradient(variableSize());
        evaluate(x.data(), gradient.data());
        std::array<poly_traj::Trajectory,3> trajectories;
        for (int drone=0; drone<3; ++drone) trajectories[drone]=minco[drone].getTraj();
        std::ofstream polynomial_file(directory+"/polynomials.json");
        polynomial_file<<std::setprecision(17)<<"{\"drones\":[";
        for (int drone=0; drone<3; ++drone) {
            if (drone) polynomial_file<<',';
            polynomial_file<<"{\"durations\":[";
            for (int segment=0; segment<pieces; ++segment) {
                if (segment) polynomial_file<<',';
                polynomial_file<<trajectories[drone][segment].getDuration();
            }
            polynomial_file<<"],\"coefficients\":[";
            for (int axis=0; axis<3; ++axis) {
                if (axis) polynomial_file<<',';
                polynomial_file<<'[';
                for (int segment=0; segment<pieces; ++segment) {
                    for (int degree=0; degree<6; ++degree) {
                        if (segment || degree) polynomial_file<<',';
                        polynomial_file<<trajectories[drone][segment].getCoeffMat()(axis,degree);
                    }
                }
                polynomial_file<<']';
            }
            polynomial_file<<"]}";
        }
        polynomial_file<<"]}\n";
        double velocity_bound=0, acceleration_bound=0;
        for (int drone=0; drone<3; ++drone) {
            velocity_bound=std::max(velocity_bound,trajectories[drone].getMaxVelRate());
            acceleration_bound=std::max(acceleration_bound,trajectories[drone].getMaxAccRate());
        }
        std::ofstream bounds(directory+"/derivative_bounds.json");
        bounds<<std::setprecision(17)<<"{\"velocity\":"<<velocity_bound
              <<",\"acceleration\":"<<acceleration_bound<<"}\n";
        std::ofstream output(directory+"/trajectory.csv");
        output << "time,drone,x,y,z,vx,vy,vz,ax,ay,az,ref_x,ref_y,ref_z\n" << std::setprecision(15);
        double start=0;
        for (int segment=0;segment<pieces;++segment) {
            double time_derivative;
            double dt=duration(x(spatialSize()+segment),time_derivative);
            int checks=std::max(100,static_cast<int>(std::ceil(dt/0.01)));
            for(int sample=0;sample<=checks;++sample) {
                if(segment>0 && sample==0) continue;
                double alpha=static_cast<double>(sample)/checks;
                double time=start+alpha*dt;
                for(int drone=0;drone<3;++drone) {
                    Vector p=trajectories[drone].getPos(time);
                    Vector v=trajectories[drone].getVel(time);
                    Vector a=trajectories[drone].getAcc(time);
                    Vector ref=(1-alpha)*guides[drone].col(segment)+alpha*guides[drone].col(segment+1);
                    output<<time<<','<<drone;
                    for(const Vector &value : {p,v,a,ref}) for(int axis=0;axis<3;++axis) output<<','<<value(axis);
                    output<<'\n';
                }
            }
            start+=dt;
        }
    }
};

int main(int argc,char **argv)
{
    try {
        if(argc<2) throw std::runtime_error("Usage: formation_planner SCENARIO_DIR [--check-gradient]");
        FormationProblem problem; problem.load(argv[1]);
        Eigen::VectorXd x=Eigen::VectorXd::Zero(problem.variableSize());
        x.tail(problem.pieces).setConstant(0.25);
        if(argc>2 && std::string(argv[2])=="--check-gradient") {
            // Exercise collision and feasibility derivatives, including active penalties.
            problem.separation *= 3;
            problem.max_velocity *= 0.5;
            problem.max_acceleration *= 0.5;
            Box check_obstacle;
            Vector center=problem.guides[0].col(problem.pieces/2);
            check_obstacle.lower=center+Vector(-0.4,-0.2,-0.4);
            check_obstacle.upper=center+Vector(0.6,0.3,0.4);
            problem.obstacles.push_back(check_obstacle);
            problem.indexObstacles();
            std::mt19937 generator(42); std::normal_distribution<double> normal;
            for(int i=0;i<x.size();++i)x(i)+=0.02*normal(generator);
            Eigen::VectorXd gradient(x.size()), scratch(x.size());
            problem.evaluate(x.data(),gradient.data());
            double maximum_error=0;
            for(int check=0;check<8;++check) {
                Eigen::VectorXd direction(x.size());
                for(int i=0;i<x.size();++i)direction(i)=normal(generator);
                direction.normalize();
                double epsilon=1e-5;
                Eigen::VectorXd plus=x+epsilon*direction, minus=x-epsilon*direction;
                double numerical=(problem.evaluate(plus.data(),scratch.data())-problem.evaluate(minus.data(),scratch.data()))/(2*epsilon);
                double analytical=gradient.dot(direction);
                double error=std::abs(numerical-analytical)/std::max(1.0,std::max(std::abs(numerical),std::abs(analytical)));
                maximum_error=std::max(maximum_error,error);
            }
            std::cout<<"gradient_relative_error="<<maximum_error<<'\n';
            return maximum_error<1e-4 ? 0 : 2;
        }
        problem.indexObstacles();
        lbfgs::lbfgs_parameter_t parameters; lbfgs::lbfgs_load_default_parameters(&parameters);
        parameters.max_iterations=1500; parameters.mem_size=16; parameters.past=10; parameters.delta=1e-7;
        double cost=0;
        auto begin=std::chrono::steady_clock::now();
        int result=lbfgs::lbfgs_optimize(x.size(),x.data(),&cost,FormationProblem::callback,nullptr,nullptr,&problem,&parameters);
        double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
        problem.exportTrajectory(argv[1],x);
        std::ofstream summary(std::string(argv[1])+"/solver.json");
        summary<<"{\"solver_code\":"<<result<<",\"cost\":"<<cost<<",\"seconds\":"<<seconds<<",\"evaluations\":"<<problem.evaluations<<"}\n";
        std::cout<<"solver_code="<<result<<" cost="<<cost<<" seconds="<<seconds<<'\n';
        return result>=0 || result==lbfgs::LBFGSERR_MAXIMUMITERATION ? 0 : 3;
    } catch(const std::exception &error) { std::cerr<<error.what()<<'\n'; return 1; }
}
