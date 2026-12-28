"""Success rate of `isaaclab play` over one episode per environment, from fixed starts.

    isaaclab play ... --num_envs 1024 --external_callback applepic_learning.pick_apple.evaluation.count_episodes

Same principle as `isaaclab_tutorial.utils.evaluation`, which only knows the vial task: the first episode of each
environment counts once, whatever its end. Prints `APPLEPIC_EVAL_RESULT={...}` and stops.
"""

import json
import os
import sys

import torch

ACTIVE = False


def count_episodes():
    global ACTIVE
    ACTIVE = True
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    from .mdp import task

    original = RslRlVecEnvWrapper.step
    data = {}

    def step(self, actions):
        env = self.unwrapped
        t = task(env)
        if not data:
            data['open'] = torch.ones(env.num_envs, dtype=torch.bool, device=env.device)
            data['ends'] = {name: torch.zeros_like(data['open'])
                            for name in (*env.termination_manager.active_terms, 'grasped', 'lifted', 'in_basket')}
            data['steps'] = torch.zeros(env.num_envs, device=env.device)
            data['start'] = t.apple_position().clone()
            data['flags'] = None
        # The milestones are erased by the reset inside `step`: read them where they are updated.
        update = t.update

        def recorded():
            update()
            data['flags'] = t.flags().clone()

        t.update = recorded
        result = original(self, actions)
        t.update = update
        data['steps'] += data['open']
        finished = result[2].bool() & data['open']
        for name in env.termination_manager.active_terms:
            data['ends'][name] |= finished & env.termination_manager.get_term(name)
        for index, name in enumerate(('grasped', 'lifted', 'in_basket')):
            data['ends'][name] |= finished & data['flags'][:, index]
        data['open'] &= ~finished
        if not data['open'].any():
            report(env, t)
            raise SystemExit(0)
        return result

    def report(env, t):
        won = data['ends']['success']
        summary = {'episodes': env.num_envs, 'success_rate': won.float().mean().item()}
        summary |= {f'{name}_rate': value.float().mean().item() for name, value in data['ends'].items()
                    if name != 'success'}
        summary['mean_time_to_success_s'] = (data['steps'][won].mean() * env.step_dt).item() if won.any() else None
        summary['success_by_diameter_mm'] = {
            f'{2000 * radius:.0f}': won[t.radius == radius].float().mean().item() for radius in t.radius.unique()}
        print('APPLEPIC_EVAL_RESULT=' + json.dumps(summary), flush=True)
        if output := os.environ.get('APPLEPIC_EVALUATION_OUTPUT'):
            episodes = [{'start': start, 'diameter': 2 * radius, 'success': bool(ok)} for start, radius, ok in
                        zip(data['start'].tolist(), t.radius.tolist(), won.tolist())]
            with open(output, 'w') as file:
                json.dump({'summary': summary, 'argv': sys.argv[1:], 'episodes': episodes}, file, indent=1)

    RslRlVecEnvWrapper.step = step
    return sys.argv[1:]
