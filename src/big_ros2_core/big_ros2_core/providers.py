_PROVIDER_IDS = {
    'capture': ('camera_topic', 'none'),
    'measurements': ('table', 'synthetic', 'none'),
    'battery': ('scripted', 'battery_topic', 'none'),
    'charging': ('timed', 'manual', 'docking'),
}


def provider_ids(kind):
    try:
        return _PROVIDER_IDS[kind]
    except KeyError as exc:
        raise ValueError(f'未知 provider kind: {kind}') from exc


def require_provider(kind, provider_id):
    if provider_id not in provider_ids(kind):
        raise ValueError(
            f'未知 provider: {kind}={provider_id!r}; 可选: {provider_ids(kind)}')
    return provider_id
