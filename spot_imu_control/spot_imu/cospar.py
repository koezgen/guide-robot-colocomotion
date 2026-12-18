"""Finite-candidate CoSpar: probit GP preferences, Laplace, Thompson sampling.

Reference: Tucker et al., https://arxiv.org/abs/1909.12316 (Algorithm 1).
No robot I/O. Ratings are descriptive; only explicit comparisons train the GP.
"""
import numpy as np
from scipy.optimize import minimize
from scipy.special import log_ndtr
from scipy.linalg import cho_factor, cho_solve


class CoSpar:
    def __init__(self, candidates, *, lengthscale=.35, noise=.5, jitter=1e-8):
        self.x = np.asarray(candidates, dtype=float)
        if self.x.ndim != 2 or len(self.x) < 2 or not np.isfinite(self.x).all():
            raise ValueError('At least two finite candidate parameter vectors required')
        if len(np.unique(self.x, axis=0)) != len(self.x):
            raise ValueError('Duplicate candidates')
        if not all(np.isfinite(v) and v > 0 for v in (lengthscale, noise, jitter)):
            raise ValueError('GP hyperparameters must be finite and positive')
        self.noise = noise
        span = np.ptp(self.x, axis=0)
        z = (self.x-self.x.min(axis=0))/np.where(span > 0, span, 1.)
        d = ((z[:, None, :]-z[None, :, :])**2).sum(axis=2)
        self.kernel = np.exp(-d/(2*lengthscale**2)) + jitter*np.eye(len(z))
        self.precision = cho_solve(cho_factor(self.kernel), np.eye(len(z)))
        self.mean = np.zeros(len(z))
        self.cov = self.kernel.copy()

    def fit(self, preferences):
        """preferences: dictionaries {winner, loser, weight}; no tie constraints.

        Weight is a power-likelihood weight, not a calibrated Likert reward.
        """
        if not preferences:
            self.mean = np.zeros(len(self.x))
            self.cov = self.kernel.copy()
            return self
        rows, weights = [], []
        for pref in preferences:
            winner, loser = pref['winner'], pref['loser']
            weight = float(pref.get('weight', 1.))
            if not (isinstance(winner, int) and isinstance(loser, int)
                    and 0 <= winner < len(self.x) and 0 <= loser < len(self.x)):
                raise ValueError('Invalid candidate index')
            if winner == loser or not np.isfinite(weight) or weight <= 0:
                raise ValueError('Invalid comparison')
            row = np.zeros(len(self.x))
            row[winner], row[loser] = 1., -1.
            rows.append(row/(np.sqrt(2)*self.noise))
            weights.append(weight)
        b, w = np.asarray(rows), np.asarray(weights)

        def terms(f):
            z = b @ f
            logp = log_ndtr(z)
            ratio = np.exp(-.5*z*z-.5*np.log(2*np.pi)-logp)
            curvature = np.maximum(ratio*(ratio+z), 0.)
            value = .5*f @ self.precision @ f - w @ logp
            grad = self.precision @ f - b.T @ (w*ratio)
            hess = self.precision + b.T @ ((w*curvature)[:, None]*b)
            return value, grad, hess

        result = minimize(lambda f: terms(f)[0], np.zeros(len(self.x)),
                          jac=lambda f: terms(f)[1], hess=lambda f: terms(f)[2],
                          method='trust-exact', options={'gtol': 1e-6, 'maxiter': 200})
        if not np.isfinite(result.x).all() or np.linalg.norm(terms(result.x)[1], np.inf) > 1e-4:
            raise RuntimeError('GP posterior did not converge; preferences were not committed')
        self.mean = result.x
        self.cov = cho_solve(cho_factor(terms(result.x)[2]), np.eye(len(self.x)))
        self.cov = (self.cov+self.cov.T)/2
        return self

    def select(self, seed):
        rng = np.random.default_rng(seed)
        sample = rng.multivariate_normal(self.mean, self.cov, method='cholesky')
        return int(np.argmax(sample))

    def summary(self):
        return {'mean': self.mean.tolist(),
                'std': np.sqrt(np.maximum(0., np.diag(self.cov))).tolist(),
                'best_candidate': int(np.argmax(self.mean))}
