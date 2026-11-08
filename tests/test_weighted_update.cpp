// Numeric tests for the weighted/robust iterated update of FAST-LIO's esekf.
//
// The test links against the *patched* include/IKFoM_toolkit/esekfom/esekfom.hpp
// and uses a plain-vector state with the same 23 DOF as FAST-LIO's state_ikfom.
// The update under test assumes a 12-column measurement Jacobian (position,
// rotation and the two extrinsics) and maps it into the 23-DOF state, so the
// reference solution is a linear MAP estimate with H = [H12 | 0].
//
// Build: see tests/run_tests.sh

#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Dense>

// esekfom.hpp calls omp_get_wtime() without including <omp.h>; FAST-LIO's
// translation units include it beforehand. Provide the same for the test.
#ifdef _OPENMP
#include <omp.h>
#else
inline double omp_get_wtime()
{
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}
#endif

#include <IKFoM_toolkit/esekfom/esekfom.hpp>

using namespace MTK;

typedef MTK::vect<3, double> vect3;
typedef MTK::vect<2, double> vect2;
typedef MTK::vect<3, double> toy_input;

// 7 * 3 + 2 = 23 DOF, the dimension of FAST-LIO's state_ikfom. All components
// are plain vectors, so boxplus/boxminus are exact and the iterated update
// converges to the closed-form linear MAP estimate.
MTK_BUILD_MANIFOLD(toy_state,
((vect3, p))
((vect3, v))
((vect3, a))
((vect3, b))
((vect3, c))
((vect3, d))
((vect3, e))
((vect2, f))
);

typedef Eigen::Matrix<double, 23, 1> StateVec;
typedef Eigen::Matrix<double, 23, 23> StateMat;

static const int kStateDim = 23;
static const int kJacobianCols = 12;

// ---------------------------------------------------------------------------
// Measurement model: z = H_eff x + noise, H_eff = [H12 | 0], dof = rows(H12).
// ---------------------------------------------------------------------------
struct MeasurementFixture
{
    Eigen::MatrixXd H12;   // dof x 12, as produced by FAST-LIO's h_share_model
    Eigen::MatrixXd Heff;  // dof x 23, H12 padded with zeros
    Eigen::VectorXd y;
    Eigen::VectorXd weights;  // empty -> unweighted
    bool use_weights = false;
};

static MeasurementFixture g_fixture;

static StateVec state_vector(const toy_state &s)
{
    StateVec x;
    x << s.p, s.v, s.a, s.b, s.c, s.d, s.e, s.f;
    return x;
}

static toy_state make_state(const StateVec &x)
{
    toy_state s;
    s.p = x.segment<3>(0);
    s.v = x.segment<3>(3);
    s.a = x.segment<3>(6);
    s.b = x.segment<3>(9);
    s.c = x.segment<3>(12);
    s.d = x.segment<3>(15);
    s.e = x.segment<3>(18);
    s.f = x.segment<2>(21);
    return s;
}

static void h_dyn_share(toy_state &s, esekfom::dyn_share_datastruct<double> &d)
{
    d.valid = true;
    d.h = g_fixture.y - g_fixture.Heff * state_vector(s);
    d.h_x = g_fixture.H12;
    if(g_fixture.use_weights)
    {
        d.weights = g_fixture.weights;
    }
    else
    {
        d.weights.resize(0);
    }
}

// Process model stubs: the update under test never calls them.
static Eigen::Matrix<double, kStateDim, 1> f_model(toy_state &, const toy_input &)
{
    return Eigen::Matrix<double, kStateDim, 1>::Zero();
}

static Eigen::Matrix<double, kStateDim, kStateDim> f_x_model(toy_state &, const toy_input &)
{
    return Eigen::Matrix<double, kStateDim, kStateDim>::Identity();
}

static Eigen::Matrix<double, kStateDim, 3> f_w_model(toy_state &, const toy_input &)
{
    return Eigen::Matrix<double, kStateDim, 3>::Zero();
}

static double kEps[kStateDim];

// Run one update. Returns the posterior state and covariance.
static void run_update(const StateVec &x0,
                       const StateMat &P0,
                       double R,
                       toy_state &x_out,
                       StateMat &P_out,
                       int robust_kernel = esekfom::ROBUST_KERNEL_NONE,
                       double robust_tuning = 1.345)
{
    esekfom::esekf<toy_state, 3, toy_input> kf(make_state(x0), P0);
    kf.init_dyn_share(f_model, f_x_model, f_w_model, h_dyn_share, 10, kEps);
    kf.set_robust_kernel(robust_kernel, robust_tuning);
    double solve_time = 0;
    kf.update_iterated_dyn_share_modified(R, solve_time);
    x_out = kf.get_x();
    P_out = kf.get_P();
}

static void set_fixture(const Eigen::MatrixXd &H12, const Eigen::VectorXd &y,
                        bool use_weights, const Eigen::VectorXd &weights)
{
    g_fixture.H12 = H12;
    g_fixture.Heff = Eigen::MatrixXd::Zero(H12.rows(), kStateDim);
    g_fixture.Heff.leftCols(kJacobianCols) = H12;
    g_fixture.y = y;
    g_fixture.use_weights = use_weights;
    g_fixture.weights = weights;
}

// ---------------------------------------------------------------------------
// Reference solutions (independent of esekfom.hpp).
// ---------------------------------------------------------------------------
static Eigen::VectorXd reference_gain_form(const Eigen::MatrixXd &H,
                                           const Eigen::VectorXd &y,
                                           const Eigen::VectorXd &w,
                                           double R,
                                           const Eigen::MatrixXd &P,
                                           const Eigen::VectorXd &x0)
{
    // Keep only measurements with w > 0: K = P H^T (H P H^T + R W^-1)^-1.
    std::vector<int> active;
    for(int i = 0; i < w.size(); i++)
    {
        if(w(i) > 0 && std::isfinite(w(i)))
        {
            active.push_back(i);
        }
    }
    const int m = static_cast<int>(active.size());
    Eigen::MatrixXd Ha(m, H.cols());
    Eigen::VectorXd ya(m), wa(m);
    for(int i = 0; i < m; i++)
    {
        Ha.row(i) = H.row(active[i]);
        ya(i) = y(active[i]);
        wa(i) = w(active[i]);
    }
    Eigen::MatrixXd S = Ha * P * Ha.transpose();
    for(int i = 0; i < m; i++)
    {
        S(i, i) += R / wa(i);
    }
    Eigen::MatrixXd K = P * Ha.transpose() * S.inverse();
    return x0 + K * (ya - Ha * x0);
}

static Eigen::VectorXd reference_info_form(const Eigen::MatrixXd &H,
                                           const Eigen::VectorXd &y,
                                           const Eigen::VectorXd &w,
                                           double R,
                                           const Eigen::MatrixXd &P,
                                           const Eigen::VectorXd &x0)
{
    // MAP in information form: (P^-1 + H^T W H / R)^-1 (P^-1 x0 + H^T W y / R).
    Eigen::MatrixXd HtWH = Eigen::MatrixXd::Zero(H.cols(), H.cols());
    Eigen::MatrixXd HtW = Eigen::MatrixXd::Zero(H.cols(), y.size());
    for(int i = 0; i < y.size(); i++)
    {
        const double wi = (w(i) > 0 && std::isfinite(w(i))) ? w(i) : 0.0;
        HtWH += wi * H.row(i).transpose() * H.row(i);
        HtW.col(i) = wi * H.row(i).transpose();
    }
    Eigen::MatrixXd A = P.inverse() + HtWH / R;
    Eigen::VectorXd b = P.inverse() * x0 + HtW * y / R;
    return A.inverse() * b;
}

// ---------------------------------------------------------------------------
// Test framework
// ---------------------------------------------------------------------------
static int g_failures = 0;
static int g_checks = 0;

static void expect_near(const char *what, double value, double reference, double tol)
{
    g_checks++;
    const double err = std::fabs(value - reference);
    if(!(err <= tol))
    {
        std::printf("  FAIL %-52s |%.3e - %.3e| = %.3e > %.1e\n",
                    what, value, reference, err, tol);
        g_failures++;
    }
}

static void expect_true(const char *what, bool ok)
{
    g_checks++;
    if(!ok)
    {
        std::printf("  FAIL %s\n", what);
        g_failures++;
    }
}

static void expect_vector_near(const char *what, const Eigen::VectorXd &a,
                               const Eigen::VectorXd &b, double tol)
{
    g_checks++;
    const double err = (a - b).cwiseAbs().maxCoeff();
    if(!(err <= tol))
    {
        std::printf("  FAIL %-52s max|diff| = %.3e > %.1e\n", what, err, tol);
        g_failures++;
    }
}

static StateMat random_spd(int n, unsigned seed)
{
    std::srand(seed);
    Eigen::MatrixXd A = Eigen::MatrixXd::Random(n, n);
    return A * A.transpose() + n * StateMat::Identity(n, n);
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------
static void test_uniform_weights_match_unweighted()
{
    std::printf("[1] uniform weights == unweighted path\n");
    const int m = 4;
    const Eigen::MatrixXd H12 = Eigen::MatrixXd::Random(m, kJacobianCols);
    const StateVec x0 = StateVec::Random();
    const StateMat P0 = random_spd(kStateDim, 1) * 1e-2;
    Eigen::MatrixXd Hfull = Eigen::MatrixXd::Zero(m, kStateDim);
    Hfull.leftCols(kJacobianCols) = H12;
    const Eigen::VectorXd y = Hfull * x0;
    const double R = 1e-3;

    set_fixture(H12, y, false, Eigen::VectorXd());
    toy_state x_plain;
    StateMat P_plain;
    run_update(x0, P0, R, x_plain, P_plain);

    set_fixture(H12, y, true, Eigen::VectorXd::Ones(m));
    toy_state x_ones;
    StateMat P_ones;
    run_update(x0, P0, R, x_ones, P_ones);

    expect_vector_near("x(weights=1) vs x(unweighted)",
                       state_vector(x_ones), state_vector(x_plain), 1e-10);
    expect_near("P(weights=1) vs P(unweighted)",
                (P_ones - P_plain).cwiseAbs().maxCoeff(), 0.0, 1e-10);
}

static void test_fractional_weights_match_map()
{
    std::printf("[2] fractional per-measurement weights == MAP (dof < n)\n");
    const int m = 4;
    const Eigen::MatrixXd H12 = Eigen::MatrixXd::Random(m, kJacobianCols);
    const StateVec x0 = StateVec::Random();
    const StateMat P0 = random_spd(kStateDim, 2) * 1e-2;
    Eigen::MatrixXd Hfull = Eigen::MatrixXd::Zero(m, kStateDim);
    Hfull.leftCols(kJacobianCols) = H12;
    const Eigen::VectorXd y = Hfull * StateVec::Random();
    const double R = 1e-3;
    Eigen::VectorXd w(m);
    w << 1.0, 0.25, 0.5, 0.01;

    set_fixture(H12, y, true, w);
    toy_state x_est;
    StateMat P_est;
    run_update(x0, P0, R, x_est, P_est);

    const Eigen::VectorXd x_ref = reference_gain_form(Hfull, y, w, R, P0, x0);
    expect_vector_near("x(weighted) vs MAP", state_vector(x_est), x_ref, 1e-9);
}

static void test_information_form_branch()
{
    std::printf("[3] dof > n branch (information form) == MAP\n");
    const int m = 30;
    const Eigen::MatrixXd H12 = Eigen::MatrixXd::Random(m, kJacobianCols);
    const StateVec x0 = StateVec::Random();
    const StateMat P0 = random_spd(kStateDim, 4) * 1e-2;
    Eigen::MatrixXd Hfull = Eigen::MatrixXd::Zero(m, kStateDim);
    Hfull.leftCols(kJacobianCols) = H12;
    const Eigen::VectorXd y = Hfull * StateVec::Random();
    const double R = 1e-3;
    Eigen::VectorXd w(m);
    for(int i = 0; i < m; i++)
    {
        w(i) = 0.2 + 0.8 * std::fabs(std::sin(1.7 * i + 0.3));
    }

    set_fixture(H12, y, true, w);
    toy_state x_est;
    StateMat P_est;
    run_update(x0, P0, R, x_est, P_est);

    const Eigen::VectorXd x_ref = reference_info_form(Hfull, y, w, R, P0, x0);
    expect_vector_near("x(information form) vs MAP", state_vector(x_est), x_ref, 1e-8);
}

static void test_zero_weights_drop_measurements()
{
    std::printf("[4] zero weight excludes a measurement\n");
    const int m = 4;
    const Eigen::MatrixXd H12 = Eigen::MatrixXd::Random(m, kJacobianCols);
    const StateVec x0 = StateVec::Random();
    const StateMat P0 = random_spd(kStateDim, 5) * 1e-2;
    Eigen::MatrixXd Hfull = Eigen::MatrixXd::Zero(m, kStateDim);
    Hfull.leftCols(kJacobianCols) = H12;
    const Eigen::VectorXd y = Hfull * StateVec::Random();
    const double R = 1e-3;
    Eigen::VectorXd w = Eigen::VectorXd::Ones(m);
    w(1) = 0.0;

    set_fixture(H12, y, true, w);
    toy_state x_est;
    StateMat P_est;
    run_update(x0, P0, R, x_est, P_est);

    const Eigen::VectorXd x_ref = reference_gain_form(Hfull, y, w, R, P0, x0);
    expect_vector_near("x(w_i=0) vs MAP without i", state_vector(x_est), x_ref, 1e-9);

    // all weights zero: no measurement information at all
    set_fixture(H12, y, true, Eigen::VectorXd::Zero(m));
    toy_state x_none;
    StateMat P_none;
    run_update(x0, P0, R, x_none, P_none);
    expect_vector_near("all w=0 keeps prior mean", state_vector(x_none), x0, 1e-12);
    expect_near("all w=0 keeps prior covariance",
                (P_none - P0).cwiseAbs().maxCoeff(), 0.0, 1e-12);

    // NaN weight behaves as zero
    Eigen::VectorXd w_nan = Eigen::VectorXd::Ones(m);
    w_nan(2) = std::nan("");
    set_fixture(H12, y, true, w_nan);
    toy_state x_nan;
    StateMat P_nan;
    run_update(x0, P0, R, x_nan, P_nan);

    Eigen::VectorXd w_zero = Eigen::VectorXd::Ones(m);
    w_zero(2) = 0.0;
    set_fixture(H12, y, true, w_zero);
    toy_state x_zero;
    StateMat P_zero;
    run_update(x0, P0, R, x_zero, P_zero);
    expect_vector_near("NaN weight == zero weight", state_vector(x_nan),
                       state_vector(x_zero), 1e-12);
}

static void test_robust_kernel_rejects_outlier()
{
    std::printf("[5] Huber/Cauchy kernels suppress a single outlier\n");
    const int m = 8;
    const Eigen::MatrixXd H12 = Eigen::MatrixXd::Random(m, kJacobianCols);
    Eigen::MatrixXd Hfull = Eigen::MatrixXd::Zero(m, kStateDim);
    Hfull.leftCols(kJacobianCols) = H12;
    const StateVec x_true = StateVec::Random();
    // Perturb only the observable subspace (the Jacobian has 12 columns); the
    // remaining 11 components are not constrained by the measurement model.
    StateVec x0 = x_true;
    x0.head(kJacobianCols) += StateVec::Random().head(kJacobianCols) * 0.02;
    const StateMat P0 = random_spd(kStateDim, 6) * 1e-2;
    const double sigma = 1.0;      // measurement sigma: comparable to the prior
    const double R = sigma * sigma;

    Eigen::VectorXd y = Hfull * x_true;
    y(3) += 50.0 * sigma;  // gross outlier

    set_fixture(H12, y, false, Eigen::VectorXd());
    toy_state x_plain;
    StateMat P_plain;
    run_update(x0, P0, R, x_plain, P_plain);
    const double err_plain = (state_vector(x_plain) - x_true).norm();

    toy_state x_huber;
    StateMat P_huber;
    run_update(x0, P0, R, x_huber, P_huber, esekfom::ROBUST_KERNEL_HUBER, 1.345);
    const double err_huber = (state_vector(x_huber) - x_true).norm();

    toy_state x_cauchy;
    StateMat P_cauchy;
    run_update(x0, P0, R, x_cauchy, P_cauchy, esekfom::ROBUST_KERNEL_CAUCHY, 2.385);
    const double err_cauchy = (state_vector(x_cauchy) - x_true).norm();

    std::printf("    |x-x_true|: plain %.3e, huber %.3e, cauchy %.3e\n",
                err_plain, err_huber, err_cauchy);
    expect_true("Huber reduces outlier bias", err_huber < 0.25 * err_plain);
    expect_true("Cauchy reduces outlier bias", err_cauchy < 0.25 * err_plain);
}

static void test_robust_kernel_is_transparent_on_clean_data()
{
    std::printf("[6] robust kernel is neutral on clean data\n");
    const int m = 8;
    const Eigen::MatrixXd H12 = Eigen::MatrixXd::Random(m, kJacobianCols);
    Eigen::MatrixXd Hfull = Eigen::MatrixXd::Zero(m, kStateDim);
    Hfull.leftCols(kJacobianCols) = H12;
    const StateVec x_true = StateVec::Random();
    const StateMat P0 = random_spd(kStateDim, 7) * 1e-3;
    const double sigma = 0.01;
    const double R = sigma * sigma;
    const Eigen::VectorXd y = Hfull * x_true;  // noiseless, no outliers

    set_fixture(H12, y, false, Eigen::VectorXd());
    toy_state x_huber;
    StateMat P_huber;
    run_update(x_true, P0, R, x_huber, P_huber, esekfom::ROBUST_KERNEL_HUBER, 1.345);
    const Eigen::VectorXd x_ref = reference_gain_form(
        Hfull, y, Eigen::VectorXd::Ones(m), R, P0, x_true);
    expect_vector_near("clean data: robust == unweighted", state_vector(x_huber),
                       x_ref, 1e-9);
}

int main()
{
    for(int i = 0; i < kStateDim; i++)
    {
        kEps[i] = 0.001;
    }

    std::printf("FAST-LIO weighted update tests\n");
    std::printf("state DOF: %d, jacobian cols: %d\n", kStateDim, kJacobianCols);
    test_uniform_weights_match_unweighted();
    test_fractional_weights_match_map();
    test_information_form_branch();
    test_zero_weights_drop_measurements();
    test_robust_kernel_rejects_outlier();
    test_robust_kernel_is_transparent_on_clean_data();

    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
