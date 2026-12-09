"""Resolve an approved execution overlay without changing model input identity."""
import copy
import hashlib
import json


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                    ensure_ascii=True, allow_nan=False).encode()).hexdigest()


def resolve_execution_binding(snapshot):
    binding = snapshot['binding']
    if 'execution_binding' not in snapshot:
        return binding
    execution = snapshot['execution_binding']
    allowed = {'schema_version', 'controller_manager', 'nominal_controller',
               'recovery_controller', 'fallback_controller', 'recovery_adapters', 'recovery_environment'}
    if (digest(binding) != snapshot['binding_hash'] or not isinstance(execution, dict) or
            type(execution.get('schema_version')) is not int or execution['schema_version'] != 1 or
            set(execution) - allowed or digest(execution) != snapshot.get('execution_binding_hash')):
        raise ValueError('execution binding identity differs')
    result = copy.deepcopy(binding)
    for key, value in execution.items():
        if key == 'schema_version':
            continue
        if key in binding and binding[key] != value:
            raise ValueError('execution binding conflicts with input binding')
        result[key] = copy.deepcopy(value)
    if any(not isinstance(result.get(key), dict) for key in allowed - {'schema_version'}):
        raise ValueError('execution binding incomplete')
    return result
