#pragma once

#include <aligator/modelling/dynamics/ode-abstract.hpp>
#include <aligator/modelling/spaces/multibody.hpp>

// x:[q, v], u:[f, a, tau_j]
struct InvWbdODE : aligator::dynamics::ODEAbstractTpl<double>
{
    using Base = ODEAbstractTpl<double>;
    using ODEData = aligator::dynamics::ContinuousDynamicsDataTpl<double>;
    using MultibodyPhaseSpace = aligator::MultibodyPhaseSpace<double>;

    InvWbdODE(const MultibodyPhaseSpace &space, int nu)
        : Base(space, nu)
    {
        const auto &model = space.getModel();
        const int &nv = model.nv;
        const int &nq = model.nq;

        const int na = nv - 6;
        const int nforce = nu - nv - na;

        /*
         xdot = [v    A = [0 I   x = [q   B = [0 0 0    u = [f
                 a]        0 0]       v]       0 I 0]        a
                                                         tau_j]
        */
        A_.setZero(space.ndx(), nq + nv);
        A_.topRightCorner(nv, nv) = MatrixXs::Identity(nv, nv);
        B_.setZero(space.ndx(), nu);
        B_.block(nv, nforce, nv, nv) = MatrixXs::Identity(nv, nv);
    }

    void forward(const ConstVectorRef &x, const ConstVectorRef &u,
                 ODEData &data) const
    {
        data.xdot_ = A_ * x + B_ * u;
    }

    void dForward(const ConstVectorRef &x, const ConstVectorRef &u,
                  ODEData &data) const
    {
        return;
    }

    virtual std::shared_ptr<ODEData> createData() const
    {
        auto data = Base::createData();
        data->Jx_ = A_;
        data->Ju_ = B_;
        return data;
    }

    MatrixXs A_, B_;
};
