"""Aprendizaje por refuerzo en línea (Recompensa/Error sostenido) para detección PVC 1/2" en NumPy puro.

Implementa dos mecanismos complementarios sin dependencias pesadas (solo NumPy + OpenCV):
  1. ``PvcOnlineRLClassifier`` (Bandit Contextual / Policy Gradient REINFORCE con baseline + Replay Buffer):
     - Extrae un vector de 12 características invariantes a rotación/escala/iluminación por candidato
       (solidez, relación de aspecto, circularidad, extent, defectos de convexidad, log-área,
       ancho menor, V medio, S medio, contraste local Lab-L, bandera base blanca y momentos de Hu).
     - Mantiene una política lineal-softmax sobre 5 acciones:
       ``['codo_pvc', 'union_pvc', 'tee_pvc', 'tubo_pvc', 'fondo_fp']`` (donde ``fondo_fp`` rechaza
       falsos positivos aprendidos por error/castigo).
     - Combina la heurística geométrica OpenCV (prior seguro desde el frame 1) con la política
       aprendida mediante un peso adaptativo ``alpha(N)`` que crece suavemente con la experiencia.
     - Soporta:
         * **Refuerzo escalar (Recompensa / Error):** ``apply_reward(features, action, reward)``
           usando gradiente de política REINFORCE con baseline móvil y decaimiento L2.
         * **Corrección supervisada de clase:** ``apply_correction(features, true_label)``
           usando gradiente de entropía cruzada + alta prioridad en el buffer de experiencia.
         * **Refuerzo sostenido con Experience Replay:** almacena hasta 500 transiciones en JSON
           persistente y realiza pasos de repaso mini-batch para evitar olvido catastrófico.

  2. ``ThresholdBandit`` (Multi-Armed Bandit UCB1 sobre perfiles de segmentación HSV):
     - Selecciona y refuerza perfiles de umbrales (``standard``, ``low_light``, ``high_glare``,
       ``strict_pvc``, ``sensitive_whitebase``) según recompensa acumulada de estabilidad/verificación.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np


RL_CLASSES: Tuple[str, ...] = ('codo_pvc', 'union_pvc', 'tee_pvc', 'tubo_pvc', 'fondo_fp')
RL_CLASS_TO_IDX: Dict[str, int] = {name: i for i, name in enumerate(RL_CLASSES)}
FEATURE_DIM = 12


@dataclass(frozen=True)
class ThresholdArm:
    """Perfil de segmentación HSV evaluado por el bandit multi-brazo."""

    name: str
    hsv_lower: Tuple[int, int, int]
    hsv_upper: Tuple[int, int, int]
    min_pvc_mean_v: float
    max_pvc_mean_s: float


DEFAULT_THRESHOLD_ARMS: Tuple[ThresholdArm, ...] = (
    ThresholdArm('standard', (0, 0, 155), (180, 65, 255), 190.0, 50.0),
    ThresholdArm('low_light', (0, 0, 130), (180, 75, 255), 168.0, 58.0),
    ThresholdArm('high_glare', (0, 0, 175), (180, 52, 255), 202.0, 42.0),
    ThresholdArm('strict_pvc', (0, 0, 165), (180, 45, 255), 198.0, 38.0),
    ThresholdArm('sensitive_whitebase', (0, 0, 145), (180, 70, 255), 180.0, 54.0),
)


def extract_contour_rl_features(
    contour: np.ndarray,
    frame_bgr: np.ndarray,
    hsv_img: np.ndarray,
    area: float,
    solidity: float,
    aspect_ratio: float,
    circularity: float,
    defects_count: int,
    min_side: float,
    on_white_base: bool = False,
) -> List[float]:
    """Extrae vector de 12 características normalizadas para clasificación y refuerzo en línea."""
    h, w = hsv_img.shape[:2]
    cmask = np.zeros((h, w), dtype=np.uint8)
    cv2.drawContours(cmask, [contour], -1, 255, -1)

    _, mean_s, mean_v, _ = cv2.mean(hsv_img, mask=cmask)

    # Extent (llenado del rectángulo mínimo rotado)
    (_, _), (rw, rh), _ = cv2.minAreaRect(contour)
    rect_area = max(1.0, float(rw * rh))
    extent = max(0.0, min(1.0, float(area) / rect_area))

    # Contraste local Lab-L entre el objeto y su anillo exterior inmediato (distingue 3D PVC de reflejos)
    k15 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
    ring_mask = cv2.subtract(cv2.dilate(cmask, k15), cmask)
    lab = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2LAB)
    L_ch = lab[:, :, 0]
    in_l = float(cv2.mean(L_ch, mask=cmask)[0])
    out_l = float(cv2.mean(L_ch, mask=ring_mask)[0]) if int(cv2.countNonZero(ring_mask)) > 10 else in_l
    contrast_l = max(-1.0, min(1.0, (in_l - out_l) / 80.0))

    # Momentos invariantes de Hu (log-transformados)
    moments = cv2.moments(contour)
    hu = cv2.HuMoments(moments).flatten()
    hu1 = float(-math.copysign(1.0, hu[0]) * math.log10(abs(hu[0]) + 1e-12)) if len(hu) > 0 else 0.0
    hu2 = float(-math.copysign(1.0, hu[1]) * math.log10(abs(hu[1]) + 1e-12)) if len(hu) > 1 else 0.0
    hu1_norm = max(-1.0, min(1.0, (hu1 - 0.7) / 1.5))
    hu2_norm = max(-1.0, min(1.0, (hu2 - 2.0) / 3.0))

    # Normalizaciones suaves en rangos aproximados [-1, 1] o [0, 1]
    aspect_norm = max(0.0, min(1.0, math.log1p(max(0.0, float(aspect_ratio) - 1.0)) / 2.2))
    area_norm = max(0.0, min(1.0, (math.log1p(max(1.0, float(area))) - 6.0) / 4.2))
    min_side_norm = max(0.0, min(1.0, float(min_side) / 90.0))
    defects_norm = max(0.0, min(1.0, float(min(int(defects_count), 3)) / 3.0))

    return [
        round(max(0.0, min(1.0, float(solidity))), 4),
        round(aspect_norm, 4),
        round(max(0.0, min(1.0, float(circularity))), 4),
        round(extent, 4),
        round(defects_norm, 4),
        round(area_norm, 4),
        round(min_side_norm, 4),
        round(max(0.0, min(1.0, float(mean_v) / 255.0)), 4),
        round(max(0.0, min(1.0, float(mean_s) / 255.0)), 4),
        round(contrast_l, 4),
        1.0 if on_white_base else 0.0,
        round(0.5 * (hu1_norm + hu2_norm), 4),
    ]


def _softmax(logits: np.ndarray) -> np.ndarray:
    shifted = logits - float(np.max(logits))
    exps = np.exp(np.clip(shifted, -30.0, 30.0))
    denom = float(np.sum(exps))
    return exps / max(denom, 1e-12)


class ThresholdBandit:
    """Multi-Armed Bandit UCB1 para adaptar perfiles HSV a cambios de iluminación."""

    def __init__(self, arms: Sequence[ThresholdArm] = DEFAULT_THRESHOLD_ARMS, exploration_c: float = 0.65) -> None:
        self.arms: Tuple[ThresholdArm, ...] = tuple(arms)
        self.c = max(0.05, float(exploration_c))
        self.counts: List[int] = [1] * len(self.arms)
        self.q_values: List[float] = [0.0] * len(self.arms)
        self.active_idx: int = 0
        self.total_pulls: int = len(self.arms)

    @property
    def active_arm(self) -> ThresholdArm:
        return self.arms[self.active_idx]

    def update_reward(self, reward: float) -> None:
        r = max(-1.0, min(1.0, float(reward)))
        i = self.active_idx
        self.counts[i] += 1
        self.total_pulls += 1
        # Media exponencial acotada para adaptarse a cambios no estacionarios de luz
        alpha = max(0.10, 1.0 / float(self.counts[i]))
        self.q_values[i] = (1.0 - alpha) * self.q_values[i] + alpha * r

    def select_next_arm(self) -> ThresholdArm:
        best_i = 0
        best_ucb = -1e9
        log_n = math.log(max(2, self.total_pulls))
        for i in range(len(self.arms)):
            ucb = self.q_values[i] + self.c * math.sqrt(log_n / float(self.counts[i]))
            if ucb > best_ucb:
                best_ucb = ucb
                best_i = i
        self.active_idx = best_i
        return self.arms[best_i]

    def to_dict(self) -> Dict[str, Any]:
        return {
            'active_idx': self.active_idx,
            'active_name': self.active_arm.name,
            'counts': list(self.counts),
            'q_values': [round(v, 4) for v in self.q_values],
            'total_pulls': self.total_pulls,
        }

    def load_dict(self, data: Dict[str, Any]) -> None:
        if not isinstance(data, dict):
            return
        counts = data.get('counts')
        qvals = data.get('q_values')
        if isinstance(counts, list) and len(counts) == len(self.arms):
            self.counts = [max(1, int(v)) for v in counts]
        if isinstance(qvals, list) and len(qvals) == len(self.arms):
            self.q_values = [float(v) for v in qvals]
        idx = int(data.get('active_idx', 0))
        self.active_idx = max(0, min(len(self.arms) - 1, idx))
        self.total_pulls = max(len(self.arms), int(data.get('total_pulls', sum(self.counts))))


class PvcOnlineRLClassifier:
    """Clasificador adaptativo por refuerzo sostenido (REINFORCE + Corrección Supervisada + Replay)."""

    def __init__(
        self,
        model_path: str = '',
        enabled: bool = True,
        learning_rate: float = 0.08,
        l2_reg: float = 0.002,
        baseline_alpha: float = 0.12,
        max_replay: int = 500,
        replay_batch_size: int = 16,
        min_samples_to_override: int = 4,
    ) -> None:
        self.model_path = os.path.expanduser(model_path) if model_path else ''
        self.enabled = bool(enabled)
        self.lr = max(0.005, min(0.5, float(learning_rate)))
        self.l2_reg = max(0.0, float(l2_reg))
        self.baseline_alpha = max(0.01, min(0.5, float(baseline_alpha)))
        self.max_replay = max(20, int(max_replay))
        self.replay_batch_size = max(4, int(replay_batch_size))
        self.min_samples_to_override = max(1, int(min_samples_to_override))

        self.n_classes = len(RL_CLASSES)
        self.n_features = FEATURE_DIM + 1  # +1 para término de sesgo (bias)
        self.W = np.zeros((self.n_classes, self.n_features), dtype=np.float64)
        self.reward_baseline = 0.0
        self.total_updates = 0
        self.positive_rewards = 0
        self.negative_rewards = 0
        self.corrections_count = 0
        self.cumulative_reward = 0.0
        self.replay_buffer: List[Dict[str, Any]] = []
        self.bandit = ThresholdBandit()

        if self.model_path and os.path.isfile(self.model_path):
            self.load()

    def _phi(self, features: Sequence[float]) -> np.ndarray:
        vec = np.zeros(self.n_features, dtype=np.float64)
        k = min(FEATURE_DIM, len(features))
        for i in range(k):
            v = float(features[i])
            vec[i] = v if math.isfinite(v) else 0.0
        vec[FEATURE_DIM] = 1.0  # bias
        return vec

    def _policy_weight(self) -> float:
        """Peso progresivo [0.0 .. 0.82] de la política RL frente al prior geométrico OpenCV."""
        if not self.enabled or self.total_updates < self.min_samples_to_override:
            return 0.0
        eff = float(self.total_updates - self.min_samples_to_override + 1)
        return min(0.82, 0.28 + 0.54 * (1.0 - math.exp(-eff / 10.0)))

    def predict_probs(self, features: Sequence[float]) -> np.ndarray:
        phi = self._phi(features)
        logits = self.W @ phi
        return _softmax(logits)

    def refine_prediction(
        self,
        heur_label: str,
        heur_conf: float,
        features: Sequence[float],
    ) -> Tuple[str, float, bool, float]:
        """Combina el prior geométrico OpenCV con la política RL aprendida.

        Devuelve ``(final_label, final_conf, was_adjusted, rl_prob_of_chosen)``.
        Si la acción ganadora es ``fondo_fp``, indica al detector que descarte el falso positivo.
        """
        if not self.enabled or not features:
            return heur_label, float(heur_conf), False, float(heur_conf)

        rl_probs = self.predict_probs(features)
        alpha = self._policy_weight()
        if alpha <= 1e-6:
            idx = RL_CLASS_TO_IDX.get(heur_label, 0)
            return heur_label, float(heur_conf), False, float(rl_probs[idx])

        # Construir distribución prior desde la heurística geométrica OpenCV
        prior = np.full(self.n_classes, 0.04, dtype=np.float64)
        if heur_label in RL_CLASS_TO_IDX:
            h_idx = RL_CLASS_TO_IDX[heur_label]
            p_main = max(0.35, min(0.95, float(heur_conf)))
            rem = (1.0 - p_main) / float(self.n_classes - 1)
            prior[:] = rem
            prior[h_idx] = p_main
        else:
            # 'incierta': prior uniforme en las 4 clases PVC y ligeramente menor en fondo
            prior[:] = np.array([0.22, 0.22, 0.22, 0.22, 0.12], dtype=np.float64)

        # Fusión bayesiana en espacio log-probabilidad (Product of Experts):
        # preserva alta confianza cuando heurística y RL coinciden, y permite que RL corrija/rechace
        # con claridad cuando ha acumulado evidencia sostenida.
        log_prior = np.log(np.clip(prior, 1e-4, 1.0))
        log_rl = np.log(np.clip(rl_probs, 1e-4, 1.0))
        posterior = _softmax((1.0 - alpha) * log_prior + alpha * log_rl)
        best_idx = int(np.argmax(posterior))
        best_label = RL_CLASSES[best_idx]
        best_conf = float(np.clip(posterior[best_idx], 0.10, 0.99))
        adjusted = (best_label != heur_label) or abs(best_conf - float(heur_conf)) >= 0.05
        return best_label, round(best_conf, 3), adjusted, round(float(rl_probs[best_idx]), 3)

    def _step_gradient_reinforce(self, phi: np.ndarray, action_idx: int, advantage: float, lr_scale: float = 1.0) -> None:
        probs = _softmax(self.W @ phi)
        one_hot = np.zeros(self.n_classes, dtype=np.float64)
        one_hot[action_idx] = 1.0
        adv = max(-1.5, min(1.5, float(advantage)))
        grad = adv * np.outer(one_hot - probs, phi) - self.l2_reg * self.W
        self.W = np.clip(self.W + (self.lr * lr_scale) * grad, -8.0, 8.0)

    def _step_gradient_supervised(self, phi: np.ndarray, target_idx: int, lr_scale: float = 1.35) -> None:
        probs = _softmax(self.W @ phi)
        one_hot = np.zeros(self.n_classes, dtype=np.float64)
        one_hot[target_idx] = 1.0
        grad = np.outer(one_hot - probs, phi) - self.l2_reg * self.W
        self.W = np.clip(self.W + (self.lr * lr_scale) * grad, -8.0, 8.0)

    def _run_replay_consolidation(self) -> None:
        """Repaso sostenido sobre experiencias previas para consolidar la política sin olvidar."""
        n = len(self.replay_buffer)
        if n < 2:
            return
        k = min(self.replay_batch_size, n)
        # Muestreo determinista ligero mezclado con las experiencias más recientes
        recent = self.replay_buffer[-min(k // 2, n):]
        stride = max(1, n // max(1, k - len(recent)))
        older = self.replay_buffer[::stride][:max(0, k - len(recent))]
        batch = recent + older
        for item in batch:
            phi = self._phi(item['features'])
            if item['kind'] == 'correction':
                t_idx = RL_CLASS_TO_IDX.get(item['target_label'])
                if t_idx is not None:
                    self._step_gradient_supervised(phi, t_idx, lr_scale=0.35)
            else:
                a_idx = RL_CLASS_TO_IDX.get(item['action_label'])
                if a_idx is not None:
                    r_val = float(item['reward'])
                    if r_val > 0.0:
                        self._step_gradient_reinforce(
                            phi, a_idx, max(0.35 * r_val, r_val - 0.35 * self.reward_baseline), lr_scale=0.45
                        )
                    else:
                        self._step_gradient_reinforce(
                            phi, a_idx, min(0.45 * r_val, r_val - 0.35 * self.reward_baseline), lr_scale=0.25
                        )
                        if r_val <= -0.8 and item['action_label'] != 'fondo_fp':
                            self._step_gradient_supervised(phi, RL_CLASS_TO_IDX['fondo_fp'], lr_scale=0.25)

    def apply_reward(
        self,
        features: Sequence[float],
        action_label: str,
        reward: float,
        update_bandit: bool = True,
        save: bool = True,
    ) -> Dict[str, Any]:
        """Aplica refuerzo escalar (recompensa positiva o error negativo) sobre la última detección."""
        a_idx = RL_CLASS_TO_IDX.get(action_label)
        if a_idx is None or not features:
            return {'ok': False, 'reason': f'Acción o features inválidos ({action_label})'}

        r = max(-1.0, min(1.0, float(reward)))
        phi = self._phi(features)

        # Ventaja con baseline móvil (garantiza dirección de signo correcta incluso en rachas de +1 o -1)
        advantage = r - 0.35 * self.reward_baseline
        if r > 0.0:
            advantage = max(0.25 * r, advantage)
            self.positive_rewards += 1
        elif r < 0.0:
            advantage = min(0.45 * r, advantage)
            self.negative_rewards += 1

        self._step_gradient_reinforce(phi, a_idx, advantage, lr_scale=1.6 if r > 0.0 else 1.1)
        # Cuando se penaliza fuertemente un falso positivo (r <= -0.8), impulsar la acción 'fondo_fp'
        if r <= -0.8 and action_label != 'fondo_fp':
            fp_idx = RL_CLASS_TO_IDX['fondo_fp']
            self._step_gradient_supervised(phi, fp_idx, lr_scale=0.80)

        self.reward_baseline = (1.0 - self.baseline_alpha) * self.reward_baseline + self.baseline_alpha * r
        self.cumulative_reward += r
        self.total_updates += 1

        self.replay_buffer.append({
            'ts': round(time.time(), 2),
            'kind': 'reward',
            'action_label': action_label,
            'reward': round(r, 3),
            'features': [round(float(v), 4) for v in features[:FEATURE_DIM]],
        })
        if len(self.replay_buffer) > self.max_replay:
            self.replay_buffer = self.replay_buffer[-self.max_replay:]

        self._run_replay_consolidation()
        if update_bandit:
            self.bandit.update_reward(r)
        if save and self.model_path:
            self.save()
        return {'ok': True, 'stats': self.stats()}

    def apply_correction(
        self,
        features: Sequence[float],
        true_label: str,
        save: bool = True,
    ) -> Dict[str, Any]:
        """Aplica corrección supervisada directa (error exacto hacia la clase correcta o fondo_fp)."""
        t_idx = RL_CLASS_TO_IDX.get(true_label)
        if t_idx is None or not features:
            return {'ok': False, 'reason': f'Clase objetivo desconocida: {true_label}'}

        phi = self._phi(features)
        # 2 pasos supervisados + consolidación en replay para aprendizaje rápido y sostenido
        self._step_gradient_supervised(phi, t_idx, lr_scale=1.5)
        self._step_gradient_supervised(phi, t_idx, lr_scale=1.0)

        self.total_updates += 1
        self.corrections_count += 1
        self.replay_buffer.append({
            'ts': round(time.time(), 2),
            'kind': 'correction',
            'target_label': true_label,
            'reward': 1.0,
            'features': [round(float(v), 4) for v in features[:FEATURE_DIM]],
        })
        if len(self.replay_buffer) > self.max_replay:
            self.replay_buffer = self.replay_buffer[-self.max_replay:]

        self._run_replay_consolidation()
        if save and self.model_path:
            self.save()
        return {'ok': True, 'stats': self.stats()}

    def reset(self, save: bool = True) -> None:
        self.W.fill(0.0)
        self.reward_baseline = 0.0
        self.total_updates = 0
        self.positive_rewards = 0
        self.negative_rewards = 0
        self.corrections_count = 0
        self.cumulative_reward = 0.0
        self.replay_buffer.clear()
        self.bandit = ThresholdBandit()
        if save and self.model_path:
            self.save()

    def stats(self) -> Dict[str, Any]:
        avg_r = round(self.cumulative_reward / max(1, self.positive_rewards + self.negative_rewards), 3)
        return {
            'enabled': self.enabled,
            'total_updates': self.total_updates,
            'positive_rewards': self.positive_rewards,
            'negative_rewards': self.negative_rewards,
            'corrections': self.corrections_count,
            'avg_reward': avg_r,
            'baseline': round(self.reward_baseline, 3),
            'policy_weight': round(self._policy_weight(), 3),
            'replay_size': len(self.replay_buffer),
            'bandit': self.bandit.to_dict(),
            'model_path': self.model_path,
        }

    def save(self) -> bool:
        if not self.model_path:
            return False
        try:
            parent = os.path.dirname(self.model_path)
            if parent:
                os.makedirs(parent, exist_ok=True)
            payload = {
                'version': 1,
                'classes': list(RL_CLASSES),
                'feature_dim': FEATURE_DIM,
                'W': [[round(float(x), 6) for x in row] for row in self.W.tolist()],
                'reward_baseline': round(float(self.reward_baseline), 6),
                'total_updates': int(self.total_updates),
                'positive_rewards': int(self.positive_rewards),
                'negative_rewards': int(self.negative_rewards),
                'corrections_count': int(self.corrections_count),
                'cumulative_reward': round(float(self.cumulative_reward), 4),
                'bandit': self.bandit.to_dict(),
                'replay_buffer': self.replay_buffer[-self.max_replay:],
            }
            tmp_path = f'{self.model_path}.tmp'
            with open(tmp_path, 'w', encoding='utf-8') as f:
                json.dump(payload, f, indent=2, ensure_ascii=False)
            os.replace(tmp_path, self.model_path)
            return True
        except Exception:
            return False

    def load(self) -> bool:
        if not self.model_path or not os.path.isfile(self.model_path):
            return False
        try:
            with open(self.model_path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            W_raw = data.get('W')
            if isinstance(W_raw, list) and len(W_raw) == self.n_classes and len(W_raw[0]) == self.n_features:
                self.W = np.array(W_raw, dtype=np.float64)
            self.reward_baseline = float(data.get('reward_baseline', 0.0))
            self.total_updates = int(data.get('total_updates', 0))
            self.positive_rewards = int(data.get('positive_rewards', 0))
            self.negative_rewards = int(data.get('negative_rewards', 0))
            self.corrections_count = int(data.get('corrections_count', 0))
            self.cumulative_reward = float(data.get('cumulative_reward', 0.0))
            if isinstance(data.get('replay_buffer'), list):
                self.replay_buffer = list(data['replay_buffer'])[-self.max_replay:]
            if isinstance(data.get('bandit'), dict):
                self.bandit.load_dict(data['bandit'])
            return True
        except Exception:
            return False
