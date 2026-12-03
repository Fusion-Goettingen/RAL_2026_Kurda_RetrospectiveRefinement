import pkgutil
import importlib
from pathlib import Path

# Get the current package's path
package_path = Path(__file__).parent

# Discover and import all modules in this package
for _, module_name, _ in pkgutil.iter_modules([str(package_path)]):
    # Skip private modules
    if module_name.startswith('_'):
        continue
    
    # Import the module
    module = importlib.import_module(f'.{module_name}', package=__name__)
    
    # Import all public classes from the module
    for attr_name in dir(module):
        attr = getattr(module, attr_name)
        
        # Only import public classes (not functions, not private)
        if (not attr_name.startswith('_') and 
            isinstance(attr, type) and 
            attr.__module__ == module.__name__):
            globals()[attr_name] = attr

# Optional: Define __all__ for cleaner imports
__all__ = [name for name in globals() if not name.startswith('_')]