"""Pruebas unitarias para aprendizaje por refuerzo sostenido (REINFORCE, corrección, replay y bandit HSV)."""

import os
import tempfile

import numpy as np

from pincher_vision.online_rl_learner import (
    FEATURE_DIM,
    PvcOnlineRLClassifier,
    RL_CLASS_TO_IDX,
    ThresholdBandit,
)


def _feat_codo() -> list:
    return [0.81, 0.22, 0.56, 0.72, 0.33, 0.50, 0.45, 0.90, 0.12, 0.55, 0.0, 0.15]


def _feat_false_positive() -> list:
    return [0.95, 0.18, 0.72, 0.85, 0.00, 0.82, 0.75, 0.76, 0.34, 0.05, 1.0, -0.20]


def _feat_tubo() -> list:
    return [0.96, 0.78, 0.48, 0.91, 0.00, 0.65, 0.38, 0.92, 0.10, 0.62, 0.0, 0.35]


def test_rl_learns_to_reject_repeated_false_positive_via_negative_reward():
    rl = PvcOnlineRLClassifier(enabled=True, learning_rate=0.14, min_samples_to_override=3)
    f_codo = _feat_codo()
    f_fp = _feat_false_positive()

    # Refuerzo sostenido: +1 para codo real, -1 para falso positivo repetido
    for _ in range(8):
        rl.apply_reward(f_codo, 'codo_pvc', +1.0, save=False)
        rl.apply_reward(f_fp, 'codo_pvc', -1.0, save=False)

    lbl_codo, conf_codo, _, p_codo = rl.refine_prediction('codo_pvc', 0.85, f_codo)
    lbl_fp, _, adj_fp, _ = rl.refine_prediction('codo_pvc', 0.85, f_fp)

    assert lbl_codo == 'codo_pvc' and conf_codo >= 0.70 and p_codo > 0.60
    assert lbl_fp == 'fondo_fp' and adj_fp is True, f'Debía rechazar el falso positivo aprendido, obtuvo {lbl_fp}'


def test_rl_supervised_correction_and_persistence_round_trip():
    with tempfile.TemporaryDirectory() as tmp:
        model_file = os.path.join(tmp, 'pvc_rl_model.json')
        rl = PvcOnlineRLClassifier(model_path=model_file, enabled=True, learning_rate=0.16, min_samples_to_override=2)
        f_tubo = _feat_tubo()
        f_codo = _feat_codo()

        for _ in range(6):
            rl.apply_correction(f_tubo, 'tubo_pvc', save=True)
            rl.apply_correction(f_codo, 'codo_pvc', save=True)

        assert os.path.isfile(model_file)

        # Recargar en nueva instancia limpia (refuerzo sostenido entre sesiones)
        rl2 = PvcOnlineRLClassifier(model_path=model_file, enabled=True, min_samples_to_override=2)
        assert rl2.total_updates == 12
        assert len(rl2.replay_buffer) == 12

        # Aunque la heurística lo clasifique mal como 'union_pvc', RL debe corregirlo a 'tubo_pvc'
        lbl, conf, adj, _ = rl2.refine_prediction('union_pvc', 0.62, f_tubo)
        assert lbl == 'tubo_pvc' and adj is True and conf >= 0.55

        probs = rl2.predict_probs(f_codo)
        assert int(np.argmax(probs)) == RL_CLASS_TO_IDX['codo_pvc']
        assert len(f_codo) == FEATURE_DIM


def test_threshold_bandit_converges_to_highest_reward_profile():
    bandit = ThresholdBandit(exploration_c=0.4)
    # Simular que el perfil 'low_light' (idx 1) produce recompensa +0.9 y el resto -0.3
    for _ in range(40):
        arm = bandit.select_next_arm()
        r = 0.9 if arm.name == 'low_light' else -0.3
        bandit.update_reward(r)

    assert bandit.active_arm.name == 'low_light'
    assert bandit.q_values[1] > max(q for i, q in enumerate(bandit.q_values) if i != 1)
