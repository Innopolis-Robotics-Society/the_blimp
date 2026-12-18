#pragma once

// Таблица параметров FC для стандартного протокола MAVLink PARAM_*
// (PARAM_REQUEST_LIST / PARAM_REQUEST_READ / PARAM_SET -> PARAM_VALUE).
//
// ADR-0005 (полная наблюдаемость/управляемость): если параметр может быть
// виден — он должен быть виден; если может быть изменён — должна быть
// возможность его изменить. Таблица держит УКАЗАТЕЛИ на живые значения
// (например, поля control::Params): правка применяется немедленно и живёт
// до перезагрузки (RAM-only — зафиксировано в handoff-fc-configurator).
//
// Имена — как param_id в MAVLink: до 16 байт, NUL-дополняются при кодировке.
// Тип значения — REAL32 (float). Ограничение min/max зажимает значение при
// записи (защита контура от нулевых/отрицательных коэффициентов).
//
// Чистое ядро: без HAL/POSIX/stdio/динамики.

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace blimp::mavlink {

class ParamTable {
public:
    // param_id в PARAM_* — 16 байт (NUL-дополненное имя).
    static constexpr size_t kNameLen = 16;
    static constexpr size_t kMaxParams = 32;

    struct Entry {
        char name[kNameLen + 1] = {};
        float *value = nullptr;
        float min_v = 0.0f;
        float max_v = 0.0f;
        bool readonly = false;
    };

    // Регистрирует параметр. false — имя пустое/длиннее kNameLen/занято,
    // нет места либо нулевой указатель.
    bool add(const char *name, float *value, float min_v, float max_v,
             bool readonly = false)
    {
        if (name == nullptr || value == nullptr || count_ >= kMaxParams ||
            !name_fits(name)) {
            return false;
        }
        if (find(name) != nullptr) {
            return false;
        }
        Entry &e = entries_[count_];
        for (size_t i = 0; i <= kNameLen; ++i) {
            e.name[i] = '\0';
        }
        for (size_t i = 0; name[i] != '\0'; ++i) {
            e.name[i] = name[i];
        }
        e.value = value;
        e.min_v = min_v;
        e.max_v = max_v;
        e.readonly = readonly;
        ++count_;
        return true;
    }

    size_t count() const { return count_; }

    // Запись по индексу (nullptr — индекс вне диапазона).
    const Entry *at(size_t index) const
    {
        return index < count_ ? &entries_[index] : nullptr;
    }

    // Поиск по имени (param_id); nullptr — нет такого.
    const Entry *find(const char *name) const
    {
        if (name == nullptr) {
            return nullptr;
        }
        for (size_t i = 0; i < count_; ++i) {
            if (name_eq(entries_[i].name, name)) {
                return &entries_[i];
            }
        }
        return nullptr;
    }

    // Индекс записи (kMaxParams — записи нет в таблице).
    size_t index_of(const Entry *e) const
    {
        if (e == nullptr || e < entries_ || e >= entries_ + count_) {
            return kMaxParams;
        }
        return static_cast<size_t>(e - entries_);
    }

    // Запись значения (PARAM_SET): не-конечные значения (NaN/Inf) ОТКЛОНЯЮТСЯ
    // (сравнения с NaN ложны — зажим бы их пропустил и отравил бы контур),
    // остальное зажимается в [min_v, max_v]; readonly не меняется. false —
    // нет параметра / readonly / не-конечное значение.
    bool set(size_t index, float value)
    {
        const Entry *e = at(index);
        if (e == nullptr || e->readonly || !std::isfinite(value)) {
            return false;
        }
        if (value < e->min_v) {
            value = e->min_v;
        } else if (value > e->max_v) {
            value = e->max_v;
        }
        *e->value = value;
        return true;
    }

    bool set_by_name(const char *name, float value)
    {
        const Entry *e = find(name);
        return e != nullptr && set(static_cast<size_t>(e - entries_), value);
    }

private:
    static bool name_fits(const char *name)
    {
        size_t i = 0;
        while (name[i] != '\0') {
            if (i >= kNameLen) {
                return false;
            }
            ++i;
        }
        return i > 0;
    }

    static bool name_eq(const char *a, const char *b)
    {
        size_t i = 0;
        while (a[i] != '\0' && a[i] == b[i]) {
            ++i;
        }
        return a[i] == b[i];
    }

    Entry entries_[kMaxParams] = {};
    size_t count_ = 0;
};

}  // namespace blimp::mavlink
