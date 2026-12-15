from __future__ import annotations

from typing import Generic, List, Type, TypeVar

import traits.api as ta
import traits.trait_types as tt
from PyQt5 import QtWidgets
from PyQt5.QtWidgets import QWidget
from traits.trait_numeric import Array

from stack_of_tasks.ui.model.object_model import ObjectModel
from stack_of_tasks.ui.model_mapping import ClassKey, ModelMapping
from stack_of_tasks.ui.widgets.matrix_view import MatrixWidget
from stack_of_tasks.ui.widgets.object_dropbown import AddableObjectDropdown, ObjectDropdown
from stack_of_tasks.ui.widgets.range import Range

from .painter_entry.data_painter import Delegate_Painter, MatrixPainter


class Mapping:
    mappings: List[MappingEntry] = []

    @classmethod
    def find_entry(
        cls,
        trait: ta.CTrait,
        owner: ta.HasTraits | type[ta.HasTraits] | None = None,
        name: str | None = None,
    ):
        trait = cls.resolve_trait(trait, owner, name)
        if trait is None:
            return

        if getattr(trait, "enum_selection") is not None:  # temp. workaround
            return Enum

        for m in cls.mappings:
            if m.matches(trait):
                return m

    @classmethod
    def find_widget(
        cls,
        trait: ta.CTrait,
        owner: ta.HasTraits | type[ta.HasTraits] | None = None,
        name: str | None = None,
    ):
        if (e := cls.find_entry(trait, owner, name)) is not None:
            return e.widget, e.setup_function

    @classmethod
    def resolve_trait(
        cls,
        trait: ta.CTrait,
        owner: ta.HasTraits | type[ta.HasTraits] | None = None,
        name: str | None = None,
    ) -> ta.CTrait | None:
        seen = set()

        while isinstance(trait.trait_type, tt.Delegate):
            if owner is None or name is None:
                return trait

            key = (id(owner), name)
            if key in seen:
                return None
            seen.add(key)

            delegate = trait.trait_type
            if isinstance(owner, type):
                delegate_trait = owner.class_traits().get(delegate.delegate)
                delegate_object = None
                delegate_class = getattr(
                    getattr(delegate_trait, "trait_type", None), "klass", None
                )
            else:
                delegate_object = getattr(owner, delegate.delegate, None)
                delegate_trait = owner.trait(delegate.delegate)
                delegate_class = (
                    type(delegate_object)
                    if delegate_object is not None
                    else getattr(
                        getattr(delegate_trait, "trait_type", None), "klass", None
                    )
                )

            if delegate.prefix_type == 0:
                target_name = name
            elif delegate.prefix_type == 1:
                target_name = delegate.prefix
            elif delegate.prefix_type == 2:
                target_name = delegate.prefix + name
            else:
                target = (
                    delegate_object
                    if delegate_object is not None
                    else delegate_class
                )
                target_name = getattr(target, "__prefix__", "") + name

            if delegate_object is not None:
                owner = delegate_object
                trait = delegate_object.trait(target_name)
            elif delegate_class is not None and hasattr(delegate_class, "class_traits"):
                owner = delegate_class
                trait = delegate_class.class_traits().get(target_name)
            else:
                return None

            if trait is None:
                return None
            name = target_name

        return trait


MappingType = TypeVar("MappingType")


class MappingEntry(Generic[MappingType]):
    traits: List[ta.CTrait]

    painter: Type[Delegate_Painter | None] = None
    widget: Type[QWidget] = None

    def __init_subclass__(cls, *args, **kwargs) -> None:
        super().__init_subclass__(*args, **kwargs)
        Mapping.mappings.append(cls)

    @classmethod
    def matches(cls, trait: ta.CTrait) -> bool:
        return any(isinstance(trait.trait_type, x) for x in cls.traits)

    @classmethod
    def setup_function(cls, trait: ta.CTrait, widget: QWidget):
        pass


class String(MappingEntry):
    traits = [tt.String, tt.BaseStr, tt.BaseCStr]
    widget = QtWidgets.QLineEdit


class Float(MappingEntry):
    traits = [tt.BaseFloat, tt.BaseCFloat]

    widget = QtWidgets.QDoubleSpinBox


class RangeEntry(MappingEntry):
    traits = [tt.BaseRange]
    widget = Range

    @classmethod
    def setup_function(cls, trait: ta.CTrait, widget: Range):
        rng: ta.Range = trait.trait_type

        widget.setMinimum(rng._low)
        widget.setMaximum(rng._high)
        widget.setExcludeHigh(rng._exclude_high)
        widget.setExcludeLow(rng._exclude_low)
        widget.setSingleStep(rng._metadata.get("step", 0.01))


class Selection(MappingEntry):
    traits = [tt.Instance]
    widget = AddableObjectDropdown

    @classmethod
    def setup_function(cls, trait: ta.CTrait, widget: AddableObjectDropdown):
        t: tt.Instance = trait.trait_type
        key = t.model_key if t.model_key is not None else t.klass

        object_model = ModelMapping.get_mapping(key)
        cls_model = ModelMapping.get_mapping(ClassKey(key))
        widget.cls_model = cls_model

        if object_model is not None:
            widget.setModel(object_model)


class Enum(MappingEntry):
    traits = [tt.BaseEnum]
    widget = ObjectDropdown

    @classmethod
    def setup_function(cls, trait: ta.CTrait, widget: ObjectDropdown):
        if getattr(trait, "enum_selection") is not None:
            widget.setModel(getattr(trait, "enum_selection"))

        else:
            widget.setModel(ObjectModel(data=trait.trait_type.values))


class Matrix(MappingEntry):
    traits = [Array]
    widget = MatrixWidget
    painter = MatrixPainter

    @classmethod
    def matches(cls, trait: ta.CTrait) -> bool:
        return isinstance(trait.trait_type, Array)
