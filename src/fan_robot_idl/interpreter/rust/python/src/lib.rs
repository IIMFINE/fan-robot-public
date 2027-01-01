use std::path::PathBuf;
use std::sync::{Arc, Mutex, MutexGuard};

use fan_robot_idl_core as core;
use pyo3::create_exception;
use pyo3::exceptions::{PyIndexError, PyKeyError, PyRuntimeError, PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{
    PyAny, PyBool, PyByteArray, PyBytes, PyList, PyMemoryView, PyModule, PyString, PyTuple,
};

create_exception!(interpreter, IdlParseError, PyValueError);
create_exception!(interpreter, IdlValueError, PyValueError);

#[pyclass(eq, eq_int, name = "ScalarType", skip_from_py_object)]
#[allow(non_camel_case_types)]
#[allow(clippy::upper_case_acronyms)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum PyScalarType {
    BOOL = 0,
    INT8 = 1,
    INT16 = 2,
    INT32 = 3,
    INT64 = 4,
    UINT8 = 5,
    UINT16 = 6,
    UINT32 = 7,
    UINT64 = 8,
    FLOAT32 = 9,
    FLOAT64 = 10,
    STRING = 11,
    BYTES = 12,
}

impl From<core::ScalarType> for PyScalarType {
    fn from(value: core::ScalarType) -> Self {
        match value {
            core::ScalarType::Bool => Self::BOOL,
            core::ScalarType::Int8 => Self::INT8,
            core::ScalarType::Int16 => Self::INT16,
            core::ScalarType::Int32 => Self::INT32,
            core::ScalarType::Int64 => Self::INT64,
            core::ScalarType::Uint8 => Self::UINT8,
            core::ScalarType::Uint16 => Self::UINT16,
            core::ScalarType::Uint32 => Self::UINT32,
            core::ScalarType::Uint64 => Self::UINT64,
            core::ScalarType::Float32 => Self::FLOAT32,
            core::ScalarType::Float64 => Self::FLOAT64,
            core::ScalarType::String => Self::STRING,
            core::ScalarType::Bytes => Self::BYTES,
        }
    }
}

#[pyclass(eq, eq_int, name = "ErrorCode", skip_from_py_object)]
#[allow(non_camel_case_types)]
#[allow(clippy::upper_case_acronyms)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum PyErrorCode {
    IO_ERROR = 0,
    INVALID_FILE_EXTENSION = 1,
    INVALID_MESSAGE_NAME = 2,
    SYNTAX_ERROR = 3,
    UNKNOWN_TYPE = 4,
    DUPLICATE_FIELD = 5,
    INVALID_ARRAY_EXTENT = 6,
    INVALID_UTF8 = 7,
    INTERNAL_ERROR = 8,
    INVALID_MESSAGE_PACK = 9,
    UNKNOWN_FIELD = 10,
    FIELD_UNSET = 11,
    TYPE_MISMATCH = 12,
    DIMENSION_MISMATCH = 13,
}

#[pyclass(frozen, name = "FieldType", skip_from_py_object)]
#[derive(Clone)]
struct PyFieldType {
    #[pyo3(get)]
    scalar: PyScalarType,
    #[pyo3(get)]
    dimensions: Vec<Option<u32>>,
}

impl From<core::FieldType> for PyFieldType {
    fn from(value: core::FieldType) -> Self {
        Self {
            scalar: value.scalar.into(),
            dimensions: value.dimensions,
        }
    }
}

#[pyclass(frozen, name = "Field", skip_from_py_object)]
#[derive(Clone)]
struct PyField {
    #[pyo3(get)]
    name: String,
    field_type: PyFieldType,
}

#[pymethods]
impl PyField {
    #[getter]
    fn r#type(&self) -> PyFieldType {
        self.field_type.clone()
    }
}

impl From<core::Field> for PyField {
    fn from(value: core::Field) -> Self {
        Self {
            name: value.name,
            field_type: value.field_type.into(),
        }
    }
}

#[pyclass(frozen, name = "MessageDefinition", skip_from_py_object)]
#[derive(Clone)]
struct PyMessageDefinition {
    inner: core::MessageDefinition,
}

#[pymethods]
impl PyMessageDefinition {
    #[getter]
    fn name(&self) -> &str {
        &self.inner.name
    }

    #[getter]
    fn fields(&self) -> Vec<PyField> {
        self.inner
            .fields
            .clone()
            .into_iter()
            .map(Into::into)
            .collect()
    }

    fn has_field(&self, name: &str) -> bool {
        self.inner.has_field(name)
    }

    fn new_message(&self) -> PyDynamicMessage {
        PyDynamicMessage::new(self.inner.new_message())
    }

    fn decode_msgpack(&self, payload: &[u8]) -> PyResult<PyDynamicMessage> {
        self.inner
            .decode_msgpack(payload)
            .map(PyDynamicMessage::new)
            .map_err(value_error_to_python)
    }
}

#[pyclass(name = "DynamicMessage", skip_from_py_object)]
#[derive(Clone)]
struct PyDynamicMessage {
    inner: Arc<Mutex<core::DynamicMessage>>,
}

impl PyDynamicMessage {
    fn new(message: core::DynamicMessage) -> Self {
        Self {
            inner: Arc::new(Mutex::new(message)),
        }
    }

    fn lock(&self) -> PyResult<MutexGuard<'_, core::DynamicMessage>> {
        self.inner
            .lock()
            .map_err(|_| PyRuntimeError::new_err("dynamic message lock is poisoned"))
    }
}

#[pymethods]
impl PyDynamicMessage {
    fn has_field(&self, name: &str) -> PyResult<bool> {
        Ok(self.lock()?.has_field(name))
    }

    fn is_set(&self, name: &str) -> PyResult<bool> {
        Ok(self.lock()?.is_set(name))
    }

    fn __contains__(&self, name: &str) -> PyResult<bool> {
        self.is_set(name)
    }

    fn __getitem__(&self, py: Python<'_>, name: &str) -> PyResult<Py<PyAny>> {
        let message = self.lock()?;
        if !message.has_field(name) {
            return Err(PyKeyError::new_err(name.to_owned()));
        }
        let Some(value) = message.get(name).cloned() else {
            return Err(PyKeyError::new_err(name.to_owned()));
        };
        drop(message);
        dynamic_to_python(py, value, self.inner.clone(), name.to_owned(), Vec::new())
    }

    fn __setitem__(&self, name: &str, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let value = python_to_dynamic(value)?;
        self.lock()?.set(name, value).map_err(value_error_to_python)
    }

    fn __len__(&self) -> PyResult<usize> {
        let message = self.lock()?;
        Ok(message
            .schema()
            .fields
            .iter()
            .filter(|field| message.is_set(&field.name))
            .count())
    }

    fn keys(&self) -> PyResult<Vec<String>> {
        let message = self.lock()?;
        Ok(message
            .schema()
            .fields
            .iter()
            .filter(|field| message.is_set(&field.name))
            .map(|field| field.name.clone())
            .collect())
    }

    fn validate(&self) -> PyResult<()> {
        self.lock()?.validate().map_err(value_error_to_python)
    }

    fn encode_msgpack<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyBytes>> {
        let payload = self
            .lock()?
            .encode_msgpack()
            .map_err(value_error_to_python)?;
        Ok(PyBytes::new(py, &payload))
    }
}

#[pyclass(name = "DynamicArray", skip_from_py_object)]
#[derive(Clone)]
struct PyDynamicArray {
    owner: Arc<Mutex<core::DynamicMessage>>,
    field_name: String,
    path: Vec<usize>,
}

impl PyDynamicArray {
    fn lock(&self) -> PyResult<MutexGuard<'_, core::DynamicMessage>> {
        self.owner
            .lock()
            .map_err(|_| PyRuntimeError::new_err("dynamic message lock is poisoned"))
    }

    fn snapshot(&self) -> PyResult<core::DynamicValue> {
        self.lock()?
            .get_at_path(&self.field_name, &self.path)
            .cloned()
            .map_err(value_error_to_python)
    }

    fn values(&self) -> PyResult<Vec<core::DynamicValue>> {
        match self.snapshot()? {
            core::DynamicValue::Array(values) => Ok(values),
            _ => Err(PyTypeError::new_err("value is not an array")),
        }
    }

    fn resolve_index(index: isize, len: usize) -> PyResult<usize> {
        let index = if index < 0 {
            len as isize + index
        } else {
            index
        };
        if index < 0 || index >= len as isize {
            return Err(PyIndexError::new_err("array index out of range"));
        }
        Ok(index as usize)
    }
}

#[pymethods]
impl PyDynamicArray {
    fn __len__(&self) -> PyResult<usize> {
        Ok(self.values()?.len())
    }

    fn __getitem__(&self, py: Python<'_>, index: isize) -> PyResult<Py<PyAny>> {
        let values = self.values()?;
        let index = Self::resolve_index(index, values.len())?;
        let value = values[index].clone();
        let mut path = self.path.clone();
        path.push(index);
        dynamic_to_python(py, value, self.owner.clone(), self.field_name.clone(), path)
    }

    fn __setitem__(&self, index: isize, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let len = self.values()?.len();
        let index = Self::resolve_index(index, len)?;
        let value = python_to_dynamic(value)?;
        self.lock()?
            .set_array_element(&self.field_name, &self.path, index, value)
            .map_err(value_error_to_python)
    }

    fn __delitem__(&self, index: isize) -> PyResult<()> {
        let len = self.values()?.len();
        let index = Self::resolve_index(index, len)?;
        self.lock()?
            .remove_array_element(&self.field_name, &self.path, index)
            .map(|_| ())
            .map_err(value_error_to_python)
    }

    fn append(&self, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let value = python_to_dynamic(value)?;
        self.lock()?
            .append_array_element(&self.field_name, &self.path, value)
            .map_err(value_error_to_python)
    }

    fn to_list(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        dynamic_snapshot_to_python(py, self.snapshot()?)
    }
}

fn attach_error_attributes(error: core::ParseError, py_error: PyErr) -> PyErr {
    Python::attach(|python| {
        let value = py_error.value(python);
        let _ = value.setattr("code", error.code.as_str());
        let _ = value.setattr("source_name", error.source_name);
        let _ = value.setattr("line", error.line);
        let _ = value.setattr("column", error.column);
        py_error
    })
}

fn parse_error_to_python(error: core::ParseError) -> PyErr {
    let py_error = PyErr::new::<IdlParseError, _>(error.to_string());
    attach_error_attributes(error, py_error)
}

fn value_error_to_python(error: core::ParseError) -> PyErr {
    let py_error = PyErr::new::<IdlValueError, _>(error.to_string());
    attach_error_attributes(error, py_error)
}

fn python_to_dynamic(value: &Bound<'_, PyAny>) -> PyResult<core::DynamicValue> {
    if value.is_instance_of::<PyBool>() {
        return value.extract::<bool>().map(core::DynamicValue::Bool);
    }
    if let Ok(value) = value.extract::<i64>() {
        return Ok(core::DynamicValue::Int64(value));
    }
    if let Ok(value) = value.extract::<u64>() {
        return Ok(core::DynamicValue::Uint64(value));
    }
    if let Ok(value) = value.extract::<f64>() {
        return Ok(core::DynamicValue::Float64(value));
    }
    if let Ok(value) = value.cast::<PyString>() {
        return Ok(core::DynamicValue::String(value.to_str()?.to_owned()));
    }
    if let Ok(value) = value.cast::<PyBytes>() {
        return Ok(core::DynamicValue::Bytes(value.as_bytes().to_vec()));
    }
    if let Ok(value) = value.cast::<PyByteArray>() {
        // SAFETY: The bytes are copied before returning to Python.
        return Ok(core::DynamicValue::Bytes(
            unsafe { value.as_bytes() }.to_vec(),
        ));
    }
    if value.is_instance_of::<PyMemoryView>() {
        let bytes = value.call_method0("tobytes")?;
        let bytes = bytes.cast::<PyBytes>()?;
        return Ok(core::DynamicValue::Bytes(bytes.as_bytes().to_vec()));
    }
    if let Ok(array) = value.extract::<PyRef<'_, PyDynamicArray>>() {
        return array.snapshot();
    }
    if value.is_instance_of::<PyList>() || value.is_instance_of::<PyTuple>() {
        let values = value
            .try_iter()?
            .map(|item| python_to_dynamic(&item?))
            .collect::<PyResult<Vec<_>>>()?;
        return Ok(core::DynamicValue::Array(values));
    }
    Err(PyTypeError::new_err(format!(
        "unsupported dynamic value type: {}",
        value.get_type().name()?
    )))
}

fn dynamic_to_python(
    py: Python<'_>,
    value: core::DynamicValue,
    owner: Arc<Mutex<core::DynamicMessage>>,
    field_name: String,
    path: Vec<usize>,
) -> PyResult<Py<PyAny>> {
    if matches!(value, core::DynamicValue::Array(_)) {
        return Ok(Py::new(
            py,
            PyDynamicArray {
                owner,
                field_name,
                path,
            },
        )?
        .into_any());
    }
    dynamic_snapshot_to_python(py, value)
}

fn dynamic_snapshot_to_python(py: Python<'_>, value: core::DynamicValue) -> PyResult<Py<PyAny>> {
    Ok(match value {
        core::DynamicValue::Bool(value) => value.into_pyobject(py)?.to_owned().unbind().into_any(),
        core::DynamicValue::Int8(value) => value.into_pyobject(py)?.unbind().into_any(),
        core::DynamicValue::Int16(value) => value.into_pyobject(py)?.unbind().into_any(),
        core::DynamicValue::Int32(value) => value.into_pyobject(py)?.unbind().into_any(),
        core::DynamicValue::Int64(value) => value.into_pyobject(py)?.unbind().into_any(),
        core::DynamicValue::Uint8(value) => value.into_pyobject(py)?.unbind().into_any(),
        core::DynamicValue::Uint16(value) => value.into_pyobject(py)?.unbind().into_any(),
        core::DynamicValue::Uint32(value) => value.into_pyobject(py)?.unbind().into_any(),
        core::DynamicValue::Uint64(value) => value.into_pyobject(py)?.unbind().into_any(),
        core::DynamicValue::Float32(value) => value.into_pyobject(py)?.unbind().into_any(),
        core::DynamicValue::Float64(value) => value.into_pyobject(py)?.unbind().into_any(),
        core::DynamicValue::String(value) => value.into_pyobject(py)?.unbind().into_any(),
        core::DynamicValue::Bytes(value) => PyBytes::new(py, &value).unbind().into_any(),
        core::DynamicValue::Array(values) => {
            let values = values
                .into_iter()
                .map(|value| dynamic_snapshot_to_python(py, value))
                .collect::<PyResult<Vec<_>>>()?;
            PyList::new(py, values)?.unbind().into_any()
        }
    })
}

#[pyfunction]
fn parse_text(source: &str, message_name: &str) -> PyResult<PyMessageDefinition> {
    core::parse_text(source, message_name)
        .map(|inner| PyMessageDefinition { inner })
        .map_err(parse_error_to_python)
}

#[pyfunction]
fn parse_file(path: PathBuf) -> PyResult<PyMessageDefinition> {
    core::parse_file(&path)
        .map(|inner| PyMessageDefinition { inner })
        .map_err(parse_error_to_python)
}

#[pymodule]
fn interpreter(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_class::<PyScalarType>()?;
    module.add_class::<PyErrorCode>()?;
    module.add_class::<PyFieldType>()?;
    module.add_class::<PyField>()?;
    module.add_class::<PyMessageDefinition>()?;
    module.add_class::<PyDynamicMessage>()?;
    module.add_class::<PyDynamicArray>()?;
    module.add("IdlParseError", module.py().get_type::<IdlParseError>())?;
    module.add("IdlValueError", module.py().get_type::<IdlValueError>())?;
    module.add_function(wrap_pyfunction!(parse_file, module)?)?;
    module.add_function(wrap_pyfunction!(parse_text, module)?)?;
    Ok(())
}
