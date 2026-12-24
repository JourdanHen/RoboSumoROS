#!/usr/bin/env python3
"""
Treinamento PPO (Stable-Baselines3) em Curriculo para o Mini-Sumo 500g:
  - Etapa 1 (--stage caixa)  : Treino contra caixa de 500g no menor ringue (Ø 55 cm)
  - Etapa 2 (--stage combate): Treino contra as 6 estrategias convencionais no maior ringue (Ø 154 cm)
  - Completo (--stage full)  : Roda Etapa 1 seguida automaticamente pela Etapa 2 com transfer learning!

Uso (com `roslaunch robo_sumo treino_rl.launch` rodando no Terminal 1):
  python3 rl/train_ppo.py --stage caixa --steps 20000
  python3 rl/train_ppo.py --stage combate --steps 50000 --resume rl/models/ppo_caixa_final.zip
"""
import argparse
import os
import sys
from collections import deque
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from env_sumo import SumoGymEnv


class WinRateLoggerCallback(BaseCallback):
    def __init__(self, stage_name: str, window: int = 20):
        super().__init__()
        self.stage_name = stage_name
        self.outcomes = deque(maxlen=window)
        self.ep_rew = 0.0
        self.ep_len = 0
        self.ep_num = 0

    def _on_step(self) -> bool:
        self.ep_rew += float(self.locals["rewards"][0])
        self.ep_len += 1
        dones = self.locals["dones"]
        infos = self.locals["infos"]
        if dones[0]:
            self.ep_num += 1
            info = infos[0]
            outcome = info.get("outcome", "timeout")
            opp = info.get("opponent", "?")
            self.outcomes.append(1 if outcome.startswith("win") else 0)
            wr = 100.0 * sum(self.outcomes) / len(self.outcomes)
            print(
                f"[{self.stage_name.upper():7s}] Ep {self.ep_num:4d} | Steps: {self.ep_len:3d} "
                f"| Opp: {opp:15s} | Result: {outcome.upper():9s} "
                f"| Rew: {self.ep_rew:+6.2f} | WinRate({len(self.outcomes):2d}): {wr:5.1f}%",
                flush=True,
            )
            self.ep_rew = 0.0
            self.ep_len = 0
        return True


def run_stage(stage: str, total_steps: int, save_dir: str, resume_path: str, device: str):
    os.makedirs(save_dir, exist_ok=True)
    env = SumoGymEnv(stage=stage)

    if resume_path and os.path.exists(resume_path):
        print(f">>> Carregando modelo previo para continuar treino ({stage}): {resume_path}")
        model = PPO.load(resume_path, env=env, device=device)
    else:
        print(f">>> Criando novo modelo PPO (MlpPolicy [128, 128]) na etapa: {stage}")
        model = PPO(
            "MlpPolicy",
            env,
            learning_rate=3e-4,
            n_steps=min(512, max(64, total_steps)),
            batch_size=64,
            n_epochs=10,
            gamma=0.99,
            gae_lambda=0.95,
            clip_range=0.2,
            ent_coef=0.01,
            policy_kwargs={"net_arch": [128, 128]},
            device=device,
            verbose=0,
        )

    ckpt_cb = CheckpointCallback(
        save_freq=max(2000, total_steps // 5),
        save_path=save_dir,
        name_prefix=f"ppo_{stage}",
    )
    log_cb = WinRateLoggerCallback(stage_name=stage)

    try:
        model.learn(total_timesteps=total_steps, callback=[ckpt_cb, log_cb], reset_num_timesteps=False)
    finally:
        stage_path = os.path.join(save_dir, f"ppo_{stage}_final.zip")
        latest_path = os.path.join(save_dir, "ppo_sumo_latest.zip")
        model.save(stage_path)
        model.save(latest_path)
        env.close()
        print(f">>> Modelo salvo em:\n    - {stage_path}\n    - {latest_path}", flush=True)

    return stage_path


def main():
    parser = argparse.ArgumentParser(description="Treino PPO em Curriculo — RoboSumoROS")
    parser.add_argument(
        "--stage",
        choices=[
            "caixa", "caixa_55", "caixa_77", "caixa_105", "caixa_154",
            "combate", "combate_55", "combate_77", "combate_105", "combate_154",
            "full", "curriculo_4ringues",
        ],
        default="combate",
        help="Etapa ('combate' sorteia os 4 ringues + 6 estrategias; 'curriculo_4ringues' roda caixa 4 ringues + combate).",
    )
    parser.add_argument("--steps", type=int, default=20000, help="Passos por etapa de caixa (ou etapa unica).")
    parser.add_argument("--steps_combate", type=int, default=80000, help="Passos da etapa 'combate' no modo 'full' ou 'curriculo_4ringues'.")
    parser.add_argument("--resume", type=str, default="", help="Caminho para modelo .zip existente para transfer learning.")
    parser.add_argument("--save_dir", type=str, default=os.path.join(SCRIPT_DIR, "models"), help="Pasta de checkpoints.")
    parser.add_argument("--device", type=str, default="cpu", help="cpu | cuda | auto (cpu e otimo p/ MLP 128x128).")
    args = parser.parse_args()

    if args.stage == "curriculo_4ringues":
        prev = args.resume
        for st in ("caixa_55", "caixa_77", "caixa_105", "caixa_154"):
            prev = run_stage(st, args.steps, args.save_dir, prev, args.device)
        run_stage("combate", args.steps_combate, args.save_dir, prev, args.device)
    elif args.stage == "full":
        stage1_model = run_stage("caixa_55", args.steps, args.save_dir, args.resume, args.device)
        run_stage("combate", args.steps_combate, args.save_dir, stage1_model, args.device)
    else:
        run_stage(args.stage, args.steps, args.save_dir, args.resume, args.device)


if __name__ == "__main__":
    main()
