"""Bounded search-method adaptation; no simulator or test-set access here."""
from __future__ import annotations

from copy import deepcopy
import hashlib
import json
import math
import random

SPACE = {
    'localization_mode': ('global_scan', 'odometry_fused'),
    'route_mode': (0, 1, 2),  # 4-neighbour, 8-neighbour, 8-neighbour + shortcuts
    'order': ('nearest', 'input', 'route_cost', 'mission_cost'),
    'occupancy_lookahead': (1, 2, 3, 4),
    'route_cache_size': (0, 8, 16, 32),
    'lidar_resume_frames': (1, 2, 3),
    'costmap_clear_votes': (1, 2, 3),
    'grasp_retry_limit': (2, 3, 4),
    # Do not search below the original validated six-frame confirmation budget.
    'scan_confirmation_budget': (6, 8, 10, 12),
}
INITIAL = dict(localization_mode='global_scan', route_mode=0, order='nearest', occupancy_lookahead=1,
               route_cache_size=0, lidar_resume_frames=1, costmap_clear_votes=1,
               grasp_retry_limit=3, scan_confirmation_budget=6)
OPERATORS = ('global', 'coordinate', 'local')
CONTEXTS = ('route_0', 'route_1', 'route_2')
METHODS = ('fixed_global', 'fixed_mixture', 'adaptive_scratch',
           'learned_frozen', 'learned_online')


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def digest(value):
    return hashlib.sha256(canonical(value).encode()).hexdigest()


def validate_policy(policy):
    if set(policy) != set(SPACE):
        raise ValueError('policy must contain exactly the declared search dimensions')
    for name, choices in SPACE.items():
        if type(policy[name]) is not type(choices[0]) or policy[name] not in choices:
            raise ValueError('out-of-domain policy: ' + name)


def simulator_settings(policy):
    validate_policy(policy)
    result = {k: v for k, v in policy.items() if k != 'route_mode'}
    result['mission_ordering'] = policy['order'] == 'mission_cost'
    if result['mission_ordering']:
        result['order'] = 'input'
    result.update(connectivity=4 if policy['route_mode'] == 0 else 8,
                  shortcut_paths=policy['route_mode'] == 2)
    return result


def fresh_model():
    return {'schema_version': 3, 'space_sha256': digest(SPACE),
            'operators': {stage: {op: {'count': 0, 'reward': 0.0} for op in OPERATORS}
                          for stage in CONTEXTS},
            'dimensions': {name: {'count': 0, 'reward': 0.0} for name in SPACE},
            'values': {name: {canonical(v): {'count': 0, 'reward': 0.0} for v in choices}
                       for name, choices in SPACE.items()},
            'feedback_count': 0}


def validate_model(model):
    template = fresh_model()
    if set(model) != set(template) or model['schema_version'] != 3:
        raise ValueError('unsupported search-model schema')
    if model['space_sha256'] != template['space_sha256']:
        raise ValueError('search-model domain differs')
    if set(model['operators']) != set(CONTEXTS) or set(model['dimensions']) != set(SPACE):
        raise ValueError('invalid search-model keys')
    all_stats = list(model['dimensions'].values())
    if set(model['values']) != set(SPACE):
        raise ValueError('invalid value-distribution dimensions')
    for name, choices in SPACE.items():
        if set(model['values'][name]) != {canonical(v) for v in choices}:
            raise ValueError('invalid categorical proposal values')
        all_stats.extend(model['values'][name].values())
    for stage in CONTEXTS:
        if set(model['operators'][stage]) != set(OPERATORS):
            raise ValueError('invalid operator set')
        all_stats.extend(model['operators'][stage].values())
    for stats in all_stats:
        if set(stats) != {'count', 'reward'} or type(stats['count']) is not int or stats['count'] < 0:
            raise ValueError('invalid observation count')
        if not isinstance(stats['reward'], (int, float)) or not math.isfinite(stats['reward']):
            raise ValueError('nonfinite reward')
        if not 0 <= stats['reward'] <= stats['count']:
            raise ValueError('reward outside observation bounds')
    total = sum(s['count'] for stage in model['operators'].values() for s in stage.values())
    if type(model['feedback_count']) is not int or model['feedback_count'] != total:
        raise ValueError('feedback count disagrees with operator observations')


def probabilities(stats):
    """Smoothed empirical gains, with a fixed exploration floor for every arm."""
    names = list(stats)
    values = [(stats[n]['reward'] + .25) / (stats[n]['count'] + 1.0) for n in names]
    top = max(values)
    weights = [math.exp((v - top) / .10) for v in values]
    total = sum(weights)
    return {n: .25 / len(names) + .75 * w / total for n, w in zip(names, weights)}


def weighted(rng, distribution):
    pick = rng.random()
    for name, probability in distribution.items():
        pick -= probability
        if pick <= 0:
            return name
    return next(reversed(distribution))


def assessment_loss(assessment):
    return (assessment['unsafe_cases'] * 1_000_000_000
            + assessment['misses'] * 1_000_000 + assessment['cost'])


def acceptable(trial, previous):
    """Fixed gate: zero unsafe cases and no newly failing individual case."""
    if len(trial['cases']) != len(previous['cases']):
        raise ValueError('incompatible evaluation batches')
    if any(a['case_id'] != b['case_id'] for a, b in zip(trial['cases'], previous['cases'])):
        raise ValueError('evaluation case ordering changed')
    return (trial['unsafe_cases'] == 0
            and all(a['miss'] <= b['miss'] for a, b in zip(trial['cases'], previous['cases']))
            and assessment_loss(trial) < assessment_loss(previous) - 1e-9)


class Searcher:
    """Learns operator allocation AND coordinate priority, not parameter values."""
    def __init__(self, method, seed, budget, model=None):
        if method not in METHODS or budget < 1:
            raise ValueError('invalid method or budget')
        self.method, self.budget = method, budget
        self.rng = random.Random(seed)
        self.model = deepcopy(model if model is not None else fresh_model())
        validate_model(self.model)
        self.learns = method in ('adaptive_scratch', 'learned_online')
        self.uses_model = method not in ('fixed_global', 'fixed_mixture')

    def propose(self, incumbent, index):
        validate_policy(incumbent)
        # Observable incumbent context; never a task ID or held-out measurement.
        stage = 'route_' + str(incumbent['route_mode'])
        operator_probs = (probabilities(self.model['operators'][stage]) if self.uses_model
                          else {op: 1 / len(OPERATORS) for op in OPERATORS})
        if self.method == 'fixed_global':
            operator_probs = {op: float(op == 'global') for op in OPERATORS}
        dimension_probs = (probabilities(self.model['dimensions']) if self.uses_model
                           else {name: 1 / len(SPACE) for name in SPACE})
        operator = weighted(self.rng, operator_probs)
        value_probs = {name: probabilities(self.model['values'][name]) if self.uses_model
                       else {canonical(v): 1 / len(choices) for v in choices}
                       for name, choices in SPACE.items()}

        def choose(name, options):
            if not self.uses_model:
                return self.rng.choice(options)
            allowed = {canonical(v): value_probs[name][canonical(v)] for v in options}
            total = sum(allowed.values())
            return json.loads(weighted(self.rng, {v: p / total for v, p in allowed.items()}))

        candidate = dict(incumbent)
        if operator == 'global':
            for name, choices in SPACE.items():
                candidate[name] = choose(name, choices)
        elif operator == 'coordinate':
            name = weighted(self.rng, dimension_probs)
            candidate[name] = choose(name, [v for v in SPACE[name] if v != incumbent[name]])
        else:
            for name, choices in SPACE.items():
                if self.rng.random() < .35:
                    i = choices.index(incumbent[name])
                    options = [j for j in (i - 1, i + 1) if 0 <= j < len(choices)]
                    candidate[name] = choose(name, [choices[j] for j in options])
        if candidate == incumbent:
            name = weighted(self.rng, dimension_probs)
            candidate[name] = choose(name, [v for v in SPACE[name] if v != incumbent[name]])
        changed = [n for n in SPACE if candidate[n] != incumbent[n]]
        validate_policy(candidate)
        return candidate, {'stage': stage, 'operator': operator, 'changed_dimensions': changed,
                           'operator_probabilities': operator_probs,
                           'dimension_probabilities': dimension_probs,
                           'value_probabilities': value_probs,
                           'evaluated_policy': dict(candidate),
                           'method_before_sha256': digest(self.model)}

    def feedback(self, proposal, before, trial, accepted):
        expected = acceptable(trial, before)
        if accepted != expected:
            raise ValueError('feedback cannot override the fixed acceptance gate')
        old, new = assessment_loss(before), assessment_loss(trial)
        reward = (.25 + .75 * min(1.0, max(0.0, (old - new) / max(1.0, abs(old))))) if accepted else 0.0
        if self.learns:
            stat = self.model['operators'][proposal['stage']][proposal['operator']]
            stat['count'] += 1
            stat['reward'] += reward
            # Only matched single-coordinate changes identify a dimension's gain.
            # A multi-parameter random success must not credit every changed knob.
            if len(proposal['changed_dimensions']) == 1:
                name = proposal['changed_dimensions'][0]
                stat = self.model['dimensions'][name]
                stat['count'] += 1
                stat['reward'] += reward
            self.model['feedback_count'] += 1
            # Outcome-quality density guides future sampling. These are empirical
            # associations, NOT causal credit for each jointly changed parameter.
            quality = 0.0
            if trial['unsafe_cases'] == 0 and trial['misses'] == 0:
                quality = math.exp(-5 * max(0.0, (new - old) / max(1.0, abs(old))))
            for name, value in proposal['evaluated_policy'].items():
                stat = self.model['values'][name][canonical(value)]
                stat['count'] += 1
                stat['reward'] += quality
        return reward
