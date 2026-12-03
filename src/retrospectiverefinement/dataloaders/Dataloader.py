# Copyright (c) 2026 Aaron Kurda
# SPDX-License-Identifier: MIT
from abc import ABC
from retrospectiverefinement.config import DataloaderConfig

class Dataloader(ABC):

    def __init__(self, config: DataloaderConfig):
        self.config = config


    def __getitem__(self,id):
        pass 

    def __next__(self):
        res = self[self.id]
        self.id += 1
        return res

    def __len__(self):
        return self.length
    
    def gt_poses(self):
        return None


def get_dataloader_class_by_name(name: str, base_class):
    for cls in base_class.__subclasses__():
        if cls.__name__ == name:
            return cls
    raise ValueError(f"No dataloader class found with name '{name}'")


def create_dataloader(name: str, base_class, *args, **kwargs):
    cls = get_dataloader_class_by_name(name, base_class)
    return cls(*args, **kwargs)

def create_dataloader_from_config(config: DataloaderConfig):
    return create_dataloader(config.type,Dataloader,config)

