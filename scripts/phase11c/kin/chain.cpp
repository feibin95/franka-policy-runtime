#include <cstdio>
#include <memory>
#include <sstream>

#include <Eigen/SVD>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_nr_jl.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf_parser/urdf_parser.hpp>

namespace {
constexpr unsigned dof = 7;

KDL::JntArray joints(const double *values) {
    KDL::JntArray result(dof);
    for (unsigned i = 0; i < dof; ++i) {
        result(i) = values[i];
    }
    return result;
}
}

extern "C" KDL::Chain *kin_create(const char *urdf, const char *expected_names) {
    try {
        KDL::Tree tree;
        auto chain = std::make_unique<KDL::Chain>();
        const auto model = urdf::parseURDF(urdf);
        if (!model || !kdl_parser::treeFromUrdfModel(*model, tree)) {
            std::fprintf(stderr, "kdl_parser could not parse URDF\n");
            return nullptr;
        }
        if (!tree.getChain("arm_base", "control_point", *chain) ||
            chain->getNrOfJoints() != dof) {
            std::fprintf(stderr, "Invalid KDL chain: %u joints\n", chain->getNrOfJoints());
            return nullptr;
        }
        std::ostringstream names;
        for (const auto &segment : chain->segments) {
            const auto &joint = segment.getJoint();
            if (joint.getType() != KDL::Joint::Fixed) {
                names << joint.getName() << '\n';
            }
        }
        if (names.str() != expected_names) {
            std::fprintf(stderr, "KDL chain joint names: %s, expected: %s", names.str().c_str(), expected_names);
            return nullptr;
        }
        return chain.release();
    } catch (const std::exception &error) {
        std::fprintf(stderr, "KDL chain construction: %s\n", error.what());
        return nullptr;
    }
}

extern "C" void kin_destroy(KDL::Chain *chain) {
    delete chain;
}

extern "C" int kin_fk(const KDL::Chain *chain, const double *q, double *pose) {
    KDL::ChainFkSolverPos_recursive fk(*chain);
    KDL::Frame frame;
    const int result = fk.JntToCart(joints(q), frame);
    if (result < 0) {
        return result;
    }
    for (unsigned i = 0; i < 3; ++i) {
        pose[i] = frame.p(i);
        for (unsigned j = 0; j < 3; ++j) {
            pose[3 + 3 * i + j] = frame.M(i, j);
        }
    }
    return result;
}

extern "C" int kin_ik(const KDL::Chain *chain, const double *q, const double *lower,
                     const double *upper, const double *pose, double *out) {
    KDL::ChainFkSolverPos_recursive fk(*chain);
    KDL::ChainIkSolverVel_pinv velocity(*chain);
    KDL::ChainIkSolverPos_NR_JL ik(*chain, joints(lower), joints(upper), fk, velocity,
                                    150, 1e-6);
    const KDL::Vector p(pose[0], pose[1], pose[2]);
    const KDL::Rotation r(pose[3], pose[4], pose[5], pose[6], pose[7], pose[8],
                          pose[9], pose[10], pose[11]);
    KDL::JntArray candidate(dof);
    const int result = ik.CartToJnt(joints(q), KDL::Frame(r, p), candidate);
    if (result < 0) {
        return result;
    }
    KDL::ChainJntToJacSolver jacobian_solver(*chain);
    KDL::Jacobian jacobian(dof);
    if (jacobian_solver.JntToJac(candidate, jacobian) < 0) {
        return -100;
    }
    const Eigen::JacobiSVD<Eigen::MatrixXd> svd(jacobian.data);
    if (svd.singularValues().minCoeff() < 1e-5) {
        return -101;
    }
    for (unsigned i = 0; i < dof; ++i) {
        out[i] = candidate(i);
    }
    return result;
}
