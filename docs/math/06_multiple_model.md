# 6. Multiple-Model Wrench Kalman Filter

A slow, quiet wrench Kalman filter ([part 4](04_momentum_wrench_kf.md)) holds a contact with little noise, but a step makes cross-axis transients ([part 4](04_momentum_wrench_kf.md#cross-axis-transients)), and a fast one is noisy.
The multiple-model option (`multipleModel.enabled`) runs two wrench filters, a slow hold model and a fast step model with the same bandwidth along every joint direction, and weighs them by how well each predicts the momentum: the interacting multiple model (IMM) estimator [1], which behaves as a self-adjusting variable-bandwidth filter [3, 4].
Implementation: [interacting_multiple_model.cpp](../../src/interacting_multiple_model.cpp) and [momentum_wrench_kf_estimator.cpp](../../src/momentum_wrench_kf_estimator.cpp); usage: [momentum_wrench_kf.md](../momentum_wrench_kf.md#multiple-model).

![Block diagram of the multiple-model wrench filter](../figures/multiple_model.svg)

Each update mixes the filters' last estimates, runs every filter on the momentum, weighs the models by the likelihood of their innovations, and combines them ([Recursion](#recursion)).


## Model Set

Both models are the wrench filter of [part 4](04_momentum_wrench_kf.md), with the same state $z = [p; F]$, momentum model, $S_p$ and $R$; they differ only in the wrench random walk:

$$
S_F^{hold} = \begin{bmatrix} s_f I_3 & 0 \\ 0 & s_\tau I_3 \end{bmatrix}, \qquad S_F^{step}(q) = \omega_s^4\,h\left(J_W R^{-1} J_W^T + \delta I_6\right)^{-1}, \qquad \delta = \frac{\sigma_{th}^2}{\max_i R_{ii}}
$$

with $\omega_s$ `stepBandwidth`, $\sigma_{th}$ `sigmaMinThreshold`, and $J_W$, $R$ of the current update: the step prior follows the configuration.
The active model $m_k$ is a Markov chain that leaves model $i$ with the probability $h/\tau_i$ per update, $\tau_i$ the mean duration of the model (`holdMeanDuration`, `stepMeanDuration`).
The hold model must be the slower of the two along every joint direction ([Switching](#switching)).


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
The reported normalized innovation squared is $\sum_j \mu_j\,e_j^TS_j^{-1}e_j$, and `diagnostics.step_probability` is $\mu_{step}$.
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
- On the UR5 benchmark, each estimator tuned for the same objective, it has the lowest mean force error and off-axis peak over nine scenarios (1.72 and 0.39 N, against 1.84 to 1.98 and 0.46 to 1.21 N for the single wrench filter, the DKF and the momentum observer), the least noise at rest (0.09 N against 0.16 to 0.22 N) and the fastest steps, and the least error under a model error in fast free motion ([benchmark](../../benchmark/README.md#results)). It lags a slow ramp, which does not switch the step model on, and nearly ignores a 10 Hz force.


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
