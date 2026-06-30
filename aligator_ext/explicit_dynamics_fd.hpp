#pragma once

#include <aligator/core/explicit-dynamics.hpp>
#include <aligator/core/manifold-base.hpp>
#include <aligator/third-party/polymorphic_cxx14.h>

namespace aligator_mpc
{
    template <typename Scalar>
    class ExplicitDynamicsFiniteDifferenceHelper
        : public aligator::ExplicitDynamicsModelTpl<Scalar>
    {
    public:
        using Base = aligator::ExplicitDynamicsModelTpl<Scalar>;
        using DataBase = aligator::ExplicitDynamicsDataTpl<Scalar>;
        using Manifold = aligator::ManifoldAbstractTpl<Scalar>;
        using ExplicitDynamics = aligator::ExplicitDynamicsModelTpl<Scalar>;
        using VectorXs = typename aligator::math_types<Scalar>::VectorXs;

        struct Data : DataBase
        {
            std::shared_ptr<DataBase> data_0;
            std::shared_ptr<DataBase> data_1;
            VectorXs dx;
            VectorXs du;
            VectorXs xp;
            VectorXs up;
            VectorXs dxnext;

            explicit Data(const ExplicitDynamicsFiniteDifferenceHelper &model)
                : DataBase(model),
                  data_0(model.func_->createData()),
                  data_1(model.func_->createData()),
                  dx(model.ndx1()),
                  du(model.nu),
                  xp(model.nx1()),
                  up(model.nu),
                  dxnext(model.ndx2())
            {
                dx.setZero();
                du.setZero();
                dxnext.setZero();
            }
        };

        ExplicitDynamicsFiniteDifferenceHelper(xyz::polymorphic<ExplicitDynamics> func,
                                               Scalar fd_eps)
            : Base(func->space_, func->nu),
              func_(func),
              fd_eps_(fd_eps)
        {
            this->space_next_ = func->space_next_;
        }

        void forward(const typename Base::ConstVectorRef &x,
                     const typename Base::ConstVectorRef &u,
                     DataBase &data) const override
        {
            Data &d = static_cast<Data &>(data);
            func_->forward(x, u, *d.data_0);
            d.xnext_ = d.data_0->xnext_;
        }

        void dForward(const typename Base::ConstVectorRef &x,
                      const typename Base::ConstVectorRef &u,
                      DataBase &data) const override
        {
            Data &d = static_cast<Data &>(data);
            const Manifold &space = this->space();
            const Manifold &space_next = this->space_next();

            func_->forward(x, u, *d.data_0);
            const auto &xnext0 = d.data_0->xnext_;
            d.xnext_ = xnext0;

            d.Jx().setZero();
            d.Ju().setZero();

            for (int i = 0; i < this->ndx1(); i++)
            {
                d.dx[i] = fd_eps_;
                space.integrate(x, d.dx, d.xp);
                func_->forward(d.xp, u, *d.data_1);
                space_next.difference(xnext0, d.data_1->xnext_, d.dxnext);
                d.Jx().col(i) = d.dxnext / fd_eps_;
                d.dx[i] = Scalar(0);
            }

            for (int i = 0; i < this->nu; i++)
            {
                d.du[i] = fd_eps_;
                d.up = u + d.du;
                func_->forward(x, d.up, *d.data_1);
                space_next.difference(xnext0, d.data_1->xnext_, d.dxnext);
                d.Ju().col(i) = d.dxnext / fd_eps_;
                d.du[i] = Scalar(0);
            }
        }

        std::shared_ptr<DataBase> createData() const override
        {
            return std::make_shared<Data>(*this);
        }

    private:
        xyz::polymorphic<ExplicitDynamics> func_;
        Scalar fd_eps_;
    };
} // namespace aligator_mpc
