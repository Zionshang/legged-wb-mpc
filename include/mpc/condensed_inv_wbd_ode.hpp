#pragma once

#include <aligator/modelling/dynamics/ode-abstract.hpp>
#include <aligator/modelling/spaces/multibody.hpp>

// x:[q, v], u:[f, a]
struct CondensedInvWbdODE : aligator::dynamics::ODEAbstractTpl<double>
{
    using Base = ODEAbstractTpl<double>;
    using MultibodyPhaseSpace = aligator::MultibodyPhaseSpace<double>;
    using ODEData = aligator::dynamics::ContinuousDynamicsDataTpl<double>;

    CondensedInvWbdODE(const MultibodyPhaseSpace &space, int nforce)
        : Base(space, nforce + space.getModel().nv)
    {
        const auto &model = space.getModel();
        const int nv = model.nv;
        const int nq = model.nq;

        A_.setZero(space.ndx(), nq + nv);
        A_.topRightCorner(nv, nv) = MatrixXs::Identity(nv, nv);

        B_.setZero(space.ndx(), nu_);
        B_.block(nv, nforce, nv, nv) = MatrixXs::Identity(nv, nv);
    }

    void forward(const ConstVectorRef &x, const ConstVectorRef &u,
                 ODEData &data) const
    {
        data.xdot_ = A_ * x + B_ * u;
    }

    void dForward(const ConstVectorRef &, const ConstVectorRef &,
                  ODEData &) const
    {
        return;
    }

    std::shared_ptr<ODEData> createData() const override
    {
        auto data = Base::createData();
        data->Jx_ = A_;
        data->Ju_ = B_;
        return data;
    }

    MatrixXs A_, B_;
};

