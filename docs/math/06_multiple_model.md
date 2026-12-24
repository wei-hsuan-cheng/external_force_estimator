# 6. Multiple-Model Wrench Kalman Filter

A slow, quiet wrench Kalman filter ([part 4](04_momentum_wrench_kf.md)) holds a contact with little noise, but a step makes cross-axis transients ([part 4](04_momentum_wrench_kf.md#cross-axis-transients)), and a fast one is noisy.
The multiple-model option (`multipleModel.enabled`) runs two wrench filters, a slow hold model and a fast step model with the same bandwidth along every joint direction, and weighs them by how well each predicts the momentum: the interacting multiple model (IMM) estimator [1], which behaves as a self-adjusting variable-bandwidth filter [3, 4].
With `multipleModel.rampModel`, a third, ramp model also estimates the rate of the wrench, and follows ramps and slow sinusoids without the lag of the hold model ([Ramp Model](#ramp-model)).
Implementation: [interacting_multiple_model.cpp](../../src/interacting_multiple_model.cpp) and [momentum_wrench_kf_estimator.cpp](../../src/momentum_wrench_kf_estimator.cpp); usage: [momentum_wrench_kf.md](../momentum_wrench_kf.md#multiple-model).

![Block diagram of the multiple-model wrench filter](../figures/multiple_model.svg)

Each update mixes the filters' last estimates, runs every filter on the momentum, weighs the models by the likelihood of their innovations, and combines them ([Recursion](#recursion)).


## Model Set

Both models are the wrench filter of [part 4](04_momentum_wrench_kf.md), with the same state $z = [p; F]$, momentum model, $S_p$ and $R$; they differ only in the wrench random walk:

$$
S_F^{hold} = \begin{bmatrix} s_f I_3 & 0 \\ 0 & s_\tau I_3 \end{bmatrix}, \qquad S_F^{step}(q) = \omega_s^4\,h\left(J_W R^{-1} J_W^T + \delta I_6\right)^{-1}, \qquad \delta = \frac{\sigma_{th}^2}{\max_i R_{ii}}
$$

with $\omega_s$ `stepBandwidth`, $\sigma_{th}$ `sigmaMinThreshold`, and $J_W$, $R$ of the current update: the step prior follows the configuration.
The active model $m_k$ is a Markov chain that leaves model $i$ with the probability $h/\tau_i$ per update, $\tau_i$ the mean duration of the model (`holdMeanDuration`, `stepMeanDuration`, `rampMeanDuration`).
The hold model must be the slower of the two along every joint direction ([Switching](#switching)).

The ramp model (`multipleModel.rampModel`) adds the wrench rate to the state, $z = [p; F; \dot F]$, with no random walk on $F$ and a white $\ddot F$ of density

$$
S_{\dot F}^{ramp}(q) = \omega_r^6\,h\left(J_W R^{-1} J_W^T + \delta I_6\right)^{-1}
$$

with $\omega_r$ `rampBandwidth`.
With it, the hold and step models carry the same state with $\dot F$ held at zero, so that all filters share one state ([Mixing with the Ramp Model](#mixing-with-the-ramp-model)).


## Step-Model Prior

At a fixed configuration with $S_p = 0$, the step model is a Butterworth low-pass along every joint direction a wrench can move, with

$$
\omega_i = \omega_s\left(\frac{\sigma_i^2}{\sigma_i^2 + \delta}\right)^{1/4}
$$

for the singular values $\sigma_i$ of $R^{-1/2}J_W^T$; for $R = rI$, $\sigma_i^2/\delta = \sigma_i(J)^2/\sigma_{th}^2$, so $\omega_i$ is within 3 % of $\omega_s$ wherever $\sigma_i(J) \geq 3\,\sigma_{th}$, and $0.84\,\omega_s$ at $\sigma_i(J) = \sigma_{th}$.
Without $\delta$ every $\omega_i$ is $\omega_s$, and a wrench step $F_0$ settles along its own axis, $\hat F(t) - F_0 = (s(t) - 1)\,F_0$ ([part 4](04_momentum_wrench_kf.md#cross-axis-transients)): the step model has no cross-axis transient.
$\delta$ caps the prior of the wrench directions that barely move the joints, whose estimate is invalid below $\sigma_{th}$ anyway ([part 4](04_momentum_wrench_kf.md#outputs)).
With $S_p$ proportional to $R$, the filters along the joint directions are still identical, of the same bandwidth and a higher damping ([part 3](03_momentum_dkf.md#momentum-process-noise)).

By the equivalence of [part 4](04_momentum_wrench_kf.md#equivalence-with-the-dkf), the step model is the DKF of $S_d = \omega_s^4hR$ with the wrench as its state: for $R = rI$, the DKF of isotropic $S_d$ with $\omega_n = \omega_s$, unlike the diagonal $S_F$ of part 4 and the full $S_F$ of one configuration, which match it at that configuration only.
Its covariance per update, $S_F^{step}h = \omega_s^4h^2\left(J_W R^{-1} J_W^T\right)^{-1}$ for $\delta = 0$, is proportional to the covariance of the least-squares wrench from one momentum measurement: the wrench may change most where one sample measures it worst, and the ratio of the two is the same in every direction.

<details>
<summary>Derivation</summary>

Let $A = R^{-1/2}J_W^T = U\Sigma V^T$ ($n \times 6$, $U$ with orthonormal columns, $V$ orthogonal).
Then $J_WR^{-1}J_W^T = A^TA = V\Sigma^2V^T$ and $S_F^{step} = \omega_s^4h\,V(\Sigma^2 + \delta I)^{-1}V^T$.
In the coordinates $d' = R^{-1/2}d$ of [part 3](03_momentum_dkf.md#anisotropic-noise-models), the disturbance $d = J_W^TF$ is a random walk of density

$$
R^{-1/2}J_W^TS_F^{step}J_WR^{-1/2} = AS_F^{step}A^T = \omega_s^4h\,U\,\Sigma^2(\Sigma^2 + \delta I)^{-1}U^T
$$

so its eigenvectors are the columns of $U$, with the eigenvalues $\lambda_i = \omega_s^4h\,\sigma_i^2/(\sigma_i^2 + \delta)$, and zero on the complement of the range of $A$ when $n > 6$, where no wrench moves the joints.
With $\omega_i = (\lambda_i/h)^{1/4}$ ([part 3](03_momentum_dkf.md#anisotropic-noise-models)), this is the bandwidth above.
For $R = rI$, $\sigma_i = \sigma_i(J)/\sqrt r$ (the rotation to the end-effector axes keeps singular values) and $\delta = \sigma_{th}^2/r$.
For $\delta = 0$ and a square $J_W$, $S_d = J_W^TS_F^{step}J_W = \omega_s^4hR$, and the least-squares wrench $(A^TA)^{-1}A^TR^{-1/2}y$ of one measurement $y = J_W^TF + \nu$, $\nu \sim \mathcal{N}(0, R)$, has the covariance $(A^TA)^{-1} = (J_WR^{-1}J_W^T)^{-1}$.

</details>


## Ramp Model

A random walk lags a ramp: the hold model of bandwidth $\omega$ trails $F = at$ by $\sqrt 2\,a/\omega$, and a slow sinusoid by about $\sqrt 2\,\omega_0/\omega$ of its amplitude, while the step model, faster and noisier, takes over in bursts.
The ramp model is the constant-rate (Wiener-process acceleration) model of target tracking [13] applied to the wrench, and the disturbance model of the higher-order disturbance observer, which estimates a polynomial disturbance of its order without steady-state error [14]:

$$
\dot p = u + J_W^TF + w_p, \qquad \frac{d}{dt}F = \dot F, \qquad \frac{d}{dt}\dot F = w_r
$$

Over an update, with $G$ as in [part 4](04_momentum_wrench_kf.md#discretization-and-recursion) and $S_r = S_{\dot F}^{ramp}$,

$$
A = \begin{bmatrix} I_n & hG & \frac{h^2}{2}G \\ 0 & I_6 & hI_6 \\ 0 & 0 & I_6 \end{bmatrix}, \qquad Q = \begin{bmatrix} hS_p + \frac{h^5}{20}GS_rG^T & \frac{h^4}{8}GS_r & \frac{h^3}{6}GS_r \\ \frac{h^4}{8}S_rG^T & \frac{h^3}{3}S_r & \frac{h^2}{2}S_r \\ \frac{h^3}{6}S_rG^T & \frac{h^2}{2}S_r & hS_r \end{bmatrix}
$$

exact for a constant $G$ and $u$ over the period.
At a fixed configuration with $S_p = 0$ and $\delta = 0$, the ramp model is, along every joint direction, the third-order Butterworth low-pass

$$
\frac{\hat F}{F} = \frac{2\omega_r^2s + \omega_r^3}{s^3 + 2\omega_r s^2 + 2\omega_r^2 s + \omega_r^3}
$$

with no error on a ramp, the error $4b/\omega_r^2$ on a parabola $F = bt^2$, and about $2\,(\omega_0/\omega_r)^2$ of the amplitude on a sinusoid of frequency $\omega_0 \ll \omega_r$, against $\sqrt 2\,\omega_0/\omega$ for a random walk of bandwidth $\omega$.
$\delta$ lowers the bandwidth of a joint direction of singular value $\sigma_i$ to $\omega_r\left(\sigma_i^2/(\sigma_i^2 + \delta)\right)^{1/6}$, as for the step model.
At activation $\dot F = 0$, with $\omega_r$ times the standard deviations of $F$.

<details>
<summary>Derivation</summary>

The rate noise reaches $\dot F$, $F$ and $p$ through $I$, $tI$ and $\frac{t^2}{2}G$ over the time $t$ left in the update, so the blocks of $Q$ are $\int_0^h$ of their products with $S_r$: for example $\int_0^h \frac{t^2}{2}G\,S_r\,\frac{t^2}{2}G^T dt = \frac{h^5}{20}GS_rG^T$ and $\int_0^h t\,S_r\,dt = \frac{h^2}{2}S_r$.
In the whitened coordinates of [part 3](03_momentum_dkf.md#anisotropic-noise-models), each joint direction is the scalar chain from $w_r$ to $p$ through three integrators, measured with the noise density $h$ and driven by the density $\lambda_i = \omega_r^6h\,\sigma_i^2/(\sigma_i^2 + \delta)$, the eigenvalue of the step-model derivation with $\omega_r^6$ in place of $\omega_s^4$.
By the symmetric root locus, the poles of the steady-state filter are the left-half-plane roots of $1 + (\lambda_i/h)\,G(-s)G(s) = 0$ with $G(s) = 1/s^3$, that is of $s^6 = \lambda_i/h = \omega^6$: $s = -\omega$ and $s = \omega e^{\pm j2\pi/3}$, so $\Delta = (s + \omega)(s^2 + \omega s + \omega^2) = s^3 + 2\omega s^2 + 2\omega^2 s + \omega^3$.
The filter $\dot{\hat p} = \hat F + k_1e$, $\dot{\hat F} = \hat{\dot F} + k_2e$, $\dot{\hat{\dot F}} = k_3e$ with $e = p - \hat p$ has $e = s^3p/\Delta$ and $\hat F = (k_2s + k_3)\,e/s^2$, so with $sp = F$, $\hat F/F = (k_2s + k_3)/\Delta$ and $k_1 = 2\omega$, $k_2 = 2\omega^2$, $k_3 = \omega^3$.
The error is $F - \hat F = s^2(s + 2\omega)\,F/\Delta$.
By the final value theorem, a ramp $a/s^2$ leaves $\lim_{s\to 0} s(s + 2\omega)\,a/\Delta = 0$ and a parabola $2b/s^3$ leaves $\lim_{s\to 0} 2b(s + 2\omega)/\Delta = 4b/\omega^2$; at $s = j\omega_0$, $\lvert s^2(s + 2\omega)/\Delta\rvert \approx 2\omega_0^2/\omega^2$.
The random walk of [part 3](03_momentum_dkf.md#steady-state-a-butterworth-low-pass) has the error $s(s + \sqrt 2\,\omega)\,F/(s^2 + \sqrt 2\,\omega s + \omega^2)$: $\sqrt 2\,a/\omega$ on a ramp and $\sqrt 2\,\omega_0/\omega$ on a sinusoid.

</details>


## Recursion

With the transition matrix $\pi_{ij} = P(m_k = j \mid m_{k-1} = i)$ and the model probabilities $\mu_i$, each update [1, 5]:

1. Predicted model probabilities: $\bar c_j = \sum_i \pi_{ij}\,\mu_i$.
2. Mixing probabilities: $\mu_{i|j} = \pi_{ij}\,\mu_i/\bar c_j$, the probability that model $i$ was active given that model $j$ is.
3. Mixing: each filter starts from the estimate the others would give under its model,

$$
\hat z_{0j} = \sum_i \mu_{i|j}\,\hat z_i, \qquad P_{0j} = \sum_i \mu_{i|j}\left(P_i + (\hat z_i - \hat z_{0j})(\hat z_i - \hat z_{0j})^T\right)
$$

4. Model-matched filtering: the update of [part 4](04_momentum_wrench_kf.md#discretization-and-recursion) of each filter from $(\hat z_{0j}, P_{0j})$, with its innovation $e_j$ and covariance $S_j$.
5. Likelihoods and model probabilities, computed in the log domain:

$$
\Lambda_j = \mathcal{N}(e_j;\ 0,\ S_j) = \frac{\exp\left(-\frac{1}{2}e_j^TS_j^{-1}e_j\right)}{\sqrt{(2\pi)^n\det S_j}}, \qquad \mu_j = \frac{\Lambda_j\,\bar c_j}{\sum_l \Lambda_l\,\bar c_l}
$$

6. Combination, for the outputs of [part 4](04_momentum_wrench_kf.md#outputs):

$$
\hat z = \sum_j \mu_j\,\hat z_j, \qquad P = \sum_j \mu_j\left(P_j + (\hat z_j - \hat z)(\hat z_j - \hat z)^T\right)
$$

The output is a probability-weighted sum, so it moves smoothly between the models instead of jumping at a switch.
The mixing hands each filter the others' estimate: after a step, the hold filter starts from the step filter's estimate instead of settling its own slow transient.
The reported normalized innovation squared is $\sum_j \mu_j\,e_j^TS_j^{-1}e_j$, `diagnostics.step_probability` is $\mu_{step}$, and `diagnostics.ramp_probability` is $\mu_{ramp}$.
At activation, both filters start as in part 4 and $\mu_i = \tau_i/\sum_l\tau_l$.
With two identical models, $\mu$ stays there and the IMM is the single filter.

<details>
<summary>Derivation</summary>

Given the measurements $Y_k$ and the model, each filter's estimate is Gaussian, $p(z \mid m_k = j, Y_k) = \mathcal{N}(\hat z_j, P_j)$ (an approximation, below).
Step 5 is Bayes' rule: $P(m_k = j \mid Y_k) \propto p(y_k \mid m_k = j, Y_{k-1})\,P(m_k = j \mid Y_{k-1})$, where $P(m_k = j \mid Y_{k-1}) = \bar c_j$ and the predictive density of the measurement under model $j$ is $\mathcal{N}(e_j; 0, S_j)$.
Step 6 is the mean and covariance of the mixture $\sum_j\mu_j\,\mathcal{N}(\hat z_j, P_j)$, by the laws of total expectation and total covariance: the minimum mean-square-error estimate given the model-conditioned Gaussians.
Step 2 is Bayes' rule on the transition, $P(m_{k-1} = i \mid m_k = j, Y_{k-1}) = \pi_{ij}\mu_i/\bar c_j$, and step 3 replaces the mixture $\sum_i\mu_{i|j}\mathcal{N}(\hat z_i, P_i)$, the prior of filter $j$, by the Gaussian of the same mean and covariance, which minimizes the Kullback–Leibler divergence from the mixture among Gaussians.
That replacement is the only approximation: the exact posterior is a mixture of $K^k$ Gaussians after $k$ updates of $K$ models, and the IMM keeps $K$ filters, at about the accuracy of the second-order generalized pseudo-Bayesian estimator of $K^2$ filters [1, 5].
With identical models, all $\hat z_j$, $P_j$ and $\Lambda_j$ are equal, $\mu$ is the stationary distribution of the chain (below) and stays there, and steps 3 and 6 return the single filter's estimate.

</details>


## Mixing with the Ramp Model

The hold and step models hold the rate at zero: their prediction sets $\dot F = 0$ with no covariance, so that all filters share one state, as the IMM may mix models of different dimension [2].
Mixed as zero, the missing rate pulls the ramp filter's rate toward zero whenever another model is likely, a bias [15, 16]: the ramp filter's estimate then follows the others', its likelihood stays low, and it does not take over.
The mixing into the ramp filter therefore fills the missing rate of the other models with the ramp filter's own rate estimate and covariance, uncorrelated with the rest, the unbiased mixing of [15] (eq. 13 of [16]): in step 3 for the ramp filter, model $i$ of the hold or step kind enters as

$$
\hat z_i^a = \begin{bmatrix} \hat p_i \\ \hat F_i \\ \hat{\dot F}_{ramp} \end{bmatrix}, \qquad P_i^a = \begin{bmatrix} P_i^{pF} & 0 \\ 0 & P_{ramp}^{\dot F\dot F} \end{bmatrix}
$$

with $P_i^{pF}$ the covariance of $[p; F]$; the hold and step filters ignore the rate.
On a 1 Hz force of 5 N in the [test](../../test/momentum_wrench_kf_test.cpp) with a slow hold model, zero filling left the error of three models at that of two (0.61 N) with the step model on throughout, and the unbiased mixing lowered it to 0.39 N with the step model on 31 % of the time.
[16] also proposes a prior over the feasible values of the missing state, best when that state jumps at a switch; the unbiased form needs no further parameter.


## Model Transition

The transition matrix is, for $K$ models,

$$
\pi_{ii} = 1 - \frac{h}{\tau_i}, \qquad \pi_{ij} = \frac{h}{(K - 1)\,\tau_i} \quad (j \neq i)
$$

the first-order discretization of a continuous-time chain that leaves model $i$ at the rate $1/\tau_i$ [5].
A stay in model $i$ lasts $\tau_i$ on average, and the stationary distribution is $\mu_i \propto \tau_i$: with `holdMeanDuration` 1 s and `stepMeanDuration` 0.05 s, the step model has the prior probability 0.05/1.05 = 0.048.
A shorter `stepMeanDuration` returns to the hold model sooner after a step, and a longer `holdMeanDuration` asks for more evidence before leaving it.

<details>
<summary>Derivation</summary>

The number of updates in model $i$ is geometric with the probability $h/\tau_i$ of leaving per update, of mean $\tau_i/h$ updates, that is $\tau_i$.
The chain is in detailed balance with $\mu_i \propto \tau_i$: $\mu_i\pi_{ij} = \mu_j\pi_{ji}$ is $\mu_i/\tau_i = \mu_j/\tau_j$.

</details>


## Switching

Each model scores its own innovation against its own predicted covariance $S_j$.
In the whitened scalar filter of [part 3](03_momentum_dkf.md#steady-state-a-butterworth-low-pass), the steady prior covariance of the momentum is $k_1r_c$, so

$$
S_j \approx r\left(1 + k_{1,j}\,h\right), \qquad k_{1,j} = 2\zeta_j\,\omega_j
$$

for a momentum gain $k_{1,j}$ well below the sampling rate: the faster filter predicts the larger innovations.
While the wrench is constant, the innovations of both filters are about the measurement noise, and the hold filter, of smaller $S_j$, has the larger likelihood.
At a step, the hold filter's innovations grow past its $S_j$ for several updates while the faster step filter keeps them within its own, and the step model takes over until the estimate has settled.
The covariances differ by about $(k_{1,step} - k_{1,hold})\,h$, below 0.07 at 1 kHz for $\omega_s$ = 49 rad/s and $S_p = 0$, so a single update weighs little, and the switch takes some tens of updates.
A hold model faster than the step model along some joint direction predicts the larger innovations there, wins after steps instead of at rest, and keeps the step model on while the wrench is constant.

The ramp model is isotropic, like the step model, so its larger innovation covariance counts along every joint direction, while the lag of the hold model counts only along the direction of the change: it takes over when that lag is large against the momentum noise.
On a sinusoid the models alternate: the ramp model fits best near the zero crossings, where the rate is largest, and the step or hold model near the peaks, where the rate is zero and the curvature largest.
Error torques of the model that change smoothly with the motion look like a ramp of the wrench as well, so the ramp model passes more of them than the hold model ([Evidence](#evidence)).


## Scoring the Transients

The root-mean-square error averages a short transient away [6], while a contact detector thresholds the estimate [7]: a transient on an axis without a wrench is a false alarm, whose threshold is its largest value.
The benchmark scores it as the off-axis peak: the largest norm of the force (or torque) error over the components whose true value has been zero for at least 0.2 s.
The tuner ([benchmark](../../benchmark/README.md#tuning)) minimizes the sum of both, averaged over the scenarios, a filter trained on the error that matters [8]:

$$
\mathcal{J} = \frac{1}{N}\sum_s\left(\mathrm{RMSE}_{f,s} + \frac{\mathrm{RMSE}_{m,s}}{L}\right) + \frac{1}{N}\sum_s\left(\hat e_{f,s} + \frac{\hat e_{m,s}}{L}\right), \qquad L = 0.1\ \text{m}
$$

with $\hat e$ the off-axis peaks of force and torque, $L$ a lever that converts torques to forces.
Consistency tests such as the normalized estimation error squared [9] check the noise model, not which axes a step goes to.


## Evidence

- The IMM [1] reaches about the accuracy of the second-order generalized pseudo-Bayesian estimator ($K^2$ filters) at the cost of $K$ filters, in simulations of switching systems.
- On maneuvering targets, an IMM of two or three filters was as good as or better than input estimation, which runs about twenty [2].
- Surveys collect its applications [3] and the theory of multiple-model estimation, with the IMM among its most cost-effective forms [4].
- On robots: an IMM tracks the contact transitions of a force-controlled compliant motion [10]; an IMM Kalman filter detects the contact mode of a legged robot while estimating its state, better than a single-model estimator [11]; and an IMM over the momentum and the external force of a quadruped detected 85 of 89 collisions with 1 false positive, against 4 to 69 false positives for the other methods compared, at a delay of 14.8 ms against 13.4 ms for the fastest [12].
- A disturbance observer with a higher-order disturbance model estimates a polynomial disturbance of that order without steady-state error [14], and polynomial models of the rate are the standard maneuver models of target tracking [13]; mixing a missing state as zero biases the IMM, and filling it with the higher-order filter's estimate removes the bias [15, 16].
- On the UR5 benchmark, each estimator tuned for the same objective, it has the lowest mean force error and off-axis peak over nine scenarios (1.72 and 0.42 N, against 1.84 to 1.98 and 0.51 to 1.27 N for the single wrench filter, the DKF and the momentum observer), the least noise at rest (0.08 N against 0.16 to 0.22 N) and the fastest steps, and the least error under a model error in fast free motion ([benchmark](../../benchmark/README.md#results)). It lags a slow ramp, which does not switch the step model on, and nearly ignores a 10 Hz force.
- With the ramp model, tuned for the same objective, the error on a 0.5 Hz force falls from 1.82 to 1.05 N and the mean over the nine scenarios stays about the same (1.71 and 0.44 N), but the switches still move the estimate by up to 1.1 N in 10 ms, the 8.3 N/s ramp does not switch the ramp model on, and under a model error in fast motion it reads up to 1.3 to 1.7 N on the axes without a force, against 0.6 to 0.7 N without it ([benchmark](../../benchmark/README.md#model-errors)).


## References

1. H. A. P. Blom and Y. Bar-Shalom, "The interacting multiple model algorithm for systems with Markovian switching coefficients," *IEEE Transactions on Automatic Control*, vol. 33, no. 8, pp. 780–783, 1988.
2. Y. Bar-Shalom, K. C. Chang and H. A. P. Blom, "Tracking a maneuvering target using input estimation versus the interacting multiple model algorithm," *IEEE Transactions on Aerospace and Electronic Systems*, vol. 25, no. 2, pp. 296–300, 1989.
3. E. Mazor, A. Averbuch, Y. Bar-Shalom and J. Dayan, "Interacting multiple model methods in target tracking: a survey," *IEEE Transactions on Aerospace and Electronic Systems*, vol. 34, no. 1, pp. 103–123, 1998.
4. X. R. Li and V. P. Jilkov, "Survey of maneuvering target tracking. Part V: Multiple-model methods," *IEEE Transactions on Aerospace and Electronic Systems*, vol. 41, no. 4, pp. 1255–1321, 2005.
5. Y. Bar-Shalom, X. R. Li and T. Kirubarajan, *Estimation with Applications to Tracking and Navigation*, Wiley, 2001, ch. 11.
6. X. R. Li and Z. Zhao, "Evaluation of estimation algorithms part I: incomprehensive measures of performance," *IEEE Transactions on Aerospace and Electronic Systems*, vol. 42, no. 4, pp. 1340–1358, 2006.
7. S. Haddadin, A. De Luca and A. Albu-Schäffer, "Robot collisions: A survey on detection, isolation, and identification," *IEEE Transactions on Robotics*, vol. 33, no. 6, pp. 1292–1312, 2017.
8. P. Abbeel, A. Coates, M. Montemerlo, A. Y. Ng and S. Thrun, "Discriminative training of Kalman filters," in *Proc. Robotics: Science and Systems (RSS)*, 2005.
9. Z. Chen, C. Heckman, S. Julier and N. Ahmed, "Weak in the NEES?: Auto-tuning Kalman filters with Bayesian optimization," in *Proc. International Conference on Information Fusion (FUSION)*, 2018.
10. L. Mihaylova, T. Lefebvre, E. Staffetti, H. Bruyninckx and J. De Schutter, "Contact transitions tracking during force-controlled compliant motion using an interacting multiple model estimator," *Information & Security*, pp. 114–129, 2002.
11. M. Menner and K. Berntorp, "Simultaneous state estimation and contact detection for legged robots by multiple-model Kalman filtering," in *Proc. European Control Conference (ECC)*, pp. 2768–2773, 2024.
12. Z. Zhou, S. Di Cairano, Y. Wang and K. Berntorp, "Simultaneous collision detection and force estimation for dynamic quadrupedal locomotion," arXiv:2504.17201, 2025.
13. X. R. Li and V. P. Jilkov, "Survey of maneuvering target tracking. Part I: Dynamic models," *IEEE Transactions on Aerospace and Electronic Systems*, vol. 39, no. 4, pp. 1333–1364, 2003.
14. K.-S. Kim, K.-H. Rew and S. Kim, "Disturbance observer for estimating higher order disturbances in time series expansion," *IEEE Transactions on Automatic Control*, vol. 55, no. 8, pp. 1905–1911, 2010.
15. T. Yuan, Y. Bar-Shalom, P. Willett, E. Mozeson, S. Pollak and D. Hardiman, "A multiple IMM estimation approach with unbiased mixing for thrusting projectiles," *IEEE Transactions on Aerospace and Electronic Systems*, vol. 48, no. 4, pp. 3250–3267, 2012.
16. K. Granström, P. Willett and Y. Bar-Shalom, "Systematic approach to IMM mixing for unequal dimension states," *IEEE Transactions on Aerospace and Electronic Systems*, vol. 51, no. 4, pp. 2975–2986, 2015.
