"""离线表：编码器 j2 → 物理 j2（含柔性补偿 + RBF）。
原先 _OFFLINE_COEF / _GLOBAL_J2_OFFSET_DEG 两个全局变量，现在封装成类。"""
import os
import math
import json
import numpy as np


class OfflineModel:
    def __init__(self, model_file: str):
        self.model_file = os.path.expanduser(model_file)
        self._coef = None
        self._global_offset_deg = 0.0

    def load(self) -> bool:
        if not os.path.exists(self.model_file):
            print(f'❌ 找不到离线表 {self.model_file}')
            return False
        try:
            m = json.load(open(self.model_file))

            resid_std = m.get('resid_std')
            if resid_std is None:
                cv = m.get('cv', {})
                tpr = cv.get('tri_plus_rbf') or cv.get('pure_tri')
                resid_std = tpr.get('cv_mean', 0.0) if tpr else 0.0
            loo_mean = m.get('loo_mean')
            if loo_mean is None:
                cv = m.get('cv', {})
                tpr = cv.get('tri_plus_rbf') or cv.get('pure_tri')
                loo_mean = tpr.get('cv_mean', 0.0) if tpr else 0.0

            self._coef = {
                'coef_main': m['coef_main'],
                'coef_load': m.get('coef_load', []),
                'use_load': m.get('use_load', False),
                'use_rbf': m.get('use_rbf', False),
                'rbf': m.get('rbf', None),
                'resid_std': float(resid_std),
                'loo_mean': float(loo_mean),
                'n_samples': m.get('n_samples', 0),
                'version': m.get('version', '?'),
                'j1_range': m.get('coverage', {}).get('j1_range', [0, 0]),
                'j2_range': m.get('coverage', {}).get('j2_range', [0, 0]),
                'j3_range': m.get('coverage', {}).get('j3_range', [0, 0]),
            }
            self._coef['rbf_centers'] = None
            self._coef['rbf_beta'] = None
            self._coef['rbf_eps'] = None
            if self._coef['use_rbf'] and self._coef['rbf']:
                rbf = self._coef['rbf']
                self._coef['rbf_centers'] = np.asarray(rbf['centers'])
                self._coef['rbf_beta'] = np.asarray(rbf['beta'])
                self._coef['rbf_eps'] = float(rbf['epsilon'])

            print(f'✅ 离线表 v{self._coef["version"]}  '
                  f'n={self._coef["n_samples"]}  '
                  f'CV={self._coef["resid_std"]:.4f}°  '
                  f'RBF={"ON" if self._coef["use_rbf"] else "OFF"}')
            return True
        except Exception as e:
            print(f'❌ 加载离线表失败: {e}')
            return False

    def has_model(self) -> bool:
        return self._coef is not None

    def set_global_offset(self, deg: float):
        self._global_offset_deg = float(deg)

    @property
    def global_offset_deg(self) -> float:
        return self._global_offset_deg

    def j2_phys(self, j1_deg, j2_enc_deg, j3_deg, load=1.0):
        if self._coef is None:
            return j2_enc_deg

        j1r = math.radians(j1_deg)
        j2r = math.radians(j2_enc_deg)
        j3r = math.radians(j3_deg)
        s1, c1 = math.sin(j1r), math.cos(j1r)
        s2, c2 = math.sin(j2r), math.cos(j2r)
        s3, c3 = math.sin(j3r), math.cos(j3r)
        feat = [1.0, s1, c1, s2, c2, s3, c3,
                s1*s2, s1*c2, c1*s2, c1*c2]
        delta = float(np.dot(feat, self._coef['coef_main']))

        if (self._coef.get('use_load')
                and load != 1.0
                and self._coef.get('coef_load')):
            delta += math.sin(j2r) * float(self._coef['coef_load'][0])

        if self._coef.get('use_rbf'):
            centers = self._coef['rbf_centers']
            beta = self._coef['rbf_beta']
            eps = self._coef['rbf_eps']
            if centers is not None and beta is not None and eps:
                p = np.array([j1_deg, j2_enc_deg, j3_deg])
                d2 = np.sum((centers - p)**2, axis=1)
                kern = np.exp(-d2 / (2.0 * eps * eps))
                delta += float(np.dot(kern, beta))

        return j2_enc_deg + delta + self._global_offset_deg

    def is_in_coverage(self, j1_deg, j2_enc_deg, j3_deg):
        if self._coef is None:
            return False
        r1 = self._coef['j1_range']
        r2 = self._coef['j2_range']
        r3 = self._coef['j3_range']
        return (r1[0] <= j1_deg <= r1[1] and
                r2[0] <= j2_enc_deg <= r2[1] and
                r3[0] <= j3_deg <= r3[1])
