#!/usr/bin/env python3
"""On-policy PPO for differential-drive segment tracking. No ROS or teacher required."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import torch
from torch import nn


class Segments:
    """Vectorized local coordinates: distance along the segment, signed offset, heading."""

    def __init__(self, n, seed):
        self.n = n
        self.rng = torch.Generator().manual_seed(seed)
        self.state = self.fresh()

    def fresh(self):
        a, b, c, f, k, lag, g = torch.rand(7, self.n, generator=self.rng)
        x = .055 + 1.6*a.square()
        y = (b-.5)*torch.minimum(.08*torch.ones_like(x), .14*x)
        yaw = torch.atan2(-y, x) + .26*(c-.5)
        return (x, y, yaw, .03+.02*f, .8+.2*k, .38+.47*lag, .75+.35*g,
                torch.zeros_like(x), torch.zeros_like(y), torch.zeros_like(x))

    def observe(self):
        x, y, yaw = self.state[:3]
        d = torch.hypot(x, y)
        blend = (d/.4).clamp(max=1.)
        return torch.stack([(d/s).clamp(max=1.)*2-1 for s in (.12, .4, 1.6)] +
                           [(torch.atan2(-y, x)-yaw)/.14, -y*blend/.05, -yaw*blend/.20], 1
                           ).clamp(-2., 2.)

    def step(self, raw):
        x, y, yaw, f, k, lag, gain, v, w, age = self.state
        before = torch.hypot(x, y)
        forward, turn = raw.tanh().unbind(1)
        target = k*(.18+.12*forward-f).clamp(min=0.)
        v = v+lag*(target-v)
        w = w+lag*(gain*.45*turn-w)
        yaw = yaw+.1*w
        x = x-.1*v*yaw.cos()
        y = y+.1*v*yaw.sin()
        d = torch.hypot(x, y)
        bearing = torch.atan2(-y, x)-yaw
        arrived = d < .023
        failed = (~arrived) & ((bearing.abs() > .16) | (x < 0.) | (age >= 119))
        # Progress per tick, time cost, lateral and pointing error, steering effort
        # and residual momentum at the terminal point. No reference actions.
        reward = (18*(before-d)-.13-.11*(y/.025).square()-.045*(bearing/.10).square()
                  -.07*turn.square() + arrived*(2.-90*v.square()) - 2.5*failed)
        done = arrived | failed
        nxt = (x, y, yaw, f, k, lag, gain, v, w, age+1)
        self.state = tuple(torch.where(done, reset, current)
                           for reset, current in zip(self.fresh(), nxt))
        return reward, done, arrived


class Actor(nn.Module):
    """Distance-dependent speed and reflection-equivariant steering."""
    def __init__(self):
        super().__init__()
        self.speed = nn.Sequential(nn.Linear(3, 24), nn.Tanh(), nn.Linear(24, 1))
        self.turn = nn.Sequential(nn.Linear(3, 24, bias=False), nn.Tanh(),
                                  nn.Linear(24, 1, bias=False))
        for net in (self.speed, self.turn):
            nn.init.orthogonal_(net[-1].weight, .01)
        nn.init.zeros_(self.speed[-1].bias)

    def forward(self, obs):
        return torch.cat([self.speed(obs[:, :3]), self.turn(obs[:, 3:])], 1)


@torch.no_grad()
def evaluate(actor):
    env = Segments(1024, 876543)
    alive = torch.ones(env.n, dtype=torch.bool)
    score, success, length = 0., 0, 0
    for _ in range(120):
        reward, done, arrived = env.step(actor(env.observe()))
        success += int((alive & arrived).sum())
        score += float(reward[alive].sum())
        length += int(alive.sum())
        alive &= ~done
        if not alive.any():
            break
    return dict(return_mean=round(score/env.n, 5), arrivals=success,
                episodes=env.n, mean_steps=round(length/env.n, 3))


def train(out, seed, updates):
    torch.set_num_threads(1)
    torch.manual_seed(seed)
    env = Segments(512, seed+1)
    actor = Actor()
    critic = nn.Sequential(nn.Linear(6, 48), nn.Tanh(), nn.Linear(48, 48), nn.Tanh(),
                           nn.Linear(48, 1))
    optimizer = torch.optim.Adam([dict(params=actor.parameters(), lr=.001),
                                  dict(params=critic.parameters(), lr=.002)], eps=1e-5)
    out.mkdir(parents=True, exist_ok=True)
    history = []
    best = -float('inf')
    for update in range(updates+1):
        if update % 10 == 0 or update == updates:
            metrics = evaluate(actor)
            history.append(dict(update=update, **metrics))
            print(update, metrics, flush=True)
            if metrics['return_mean'] > best:
                best, chosen = metrics['return_mean'], update
                weights = {name: p.detach().numpy().copy() for name, p in actor.named_parameters()}
                np.savez(out/'segment_ppo.npz', **weights)
        if update == updates:
            break
        frac = update/updates
        std = torch.tensor([.48-.32*frac, .31-.23*frac])
        optimizer.param_groups[0]['lr'] = .001*(1.-.90*frac)
        # The likelihood ratio uses the same pre-tanh variate for the old and
        # new policies. The common transformation Jacobian cancels.
        rollout = []
        with torch.no_grad():
            for step in range(48):
                obs = env.observe()
                mu = actor(obs)
                noise = torch.randn_like(mu)
                action = mu+std*noise
                logp = -.5*noise.square().sum(1)
                value = critic(obs).flatten()
                reward, done, _ = env.step(action)
                rollout.append((obs, action, logp, value, reward, (~done).float()))
            bootstrap = critic(env.observe()).flatten()
            gae = torch.zeros(env.n)
            advantages = []
            for _, _, _, value, reward, mask in reversed(rollout):
                delta = reward+.98*mask*bootstrap-value
                gae = delta+.98*.95*mask*gae
                advantages.append(gae)
                bootstrap = value
            obs, actions, logp, values = [torch.cat(x) for x in list(zip(*rollout))[:4]]
            advantage = torch.cat(advantages[::-1])
            returns = values+advantage
            advantage = (advantage-advantage.mean())/(advantage.std()+1e-8)
        for _ in range(4):
            for idx in torch.randperm(len(obs)).split(2048):
                states = obs[idx]
                new = -.5*((actions[idx]-actor(states))/std).square().sum(1)
                ratio = (new-logp[idx]).exp()
                gain = torch.minimum(ratio*advantage[idx], ratio.clamp(.8, 1.2)*advantage[idx])
                loss = -gain.mean()+.5*(critic(states).flatten()-returns[idx]).square().mean()
                optimizer.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(actor.parameters(), .5)
                nn.utils.clip_grad_norm_(critic.parameters(), 1.)
                optimizer.step()
    report = dict(seed=seed, torch=torch.__version__, updates=updates,
                  transitions=updates*env.n*48, selected=chosen, selected_steps=chosen*env.n*48,
                  sha256=hashlib.sha256((out/'segment_ppo.npz').read_bytes()).hexdigest(),
                  validation=history)
    (out/'training.json').write_text(json.dumps(report, indent=2)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--seed', type=int, default=2026)
    parser.add_argument('--updates', type=int, default=150)
    options = parser.parse_args()
    train(options.out, options.seed, options.updates)
