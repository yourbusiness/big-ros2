class ConfigError(ValueError):
    """Base class for actionable framework configuration errors."""


class SiteConfigError(ConfigError):
    """Site selection, loading, or cross-file validation failed."""
