use std::collections::HashSet;
use std::fmt;
use std::fs;
use std::io::Cursor;
use std::path::Path;
use std::slice;
use std::str;

#[repr(u32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ScalarType {
    Bool = 0,
    Int8 = 1,
    Int16 = 2,
    Int32 = 3,
    Int64 = 4,
    Uint8 = 5,
    Uint16 = 6,
    Uint32 = 7,
    Uint64 = 8,
    Float32 = 9,
    Float64 = 10,
    String = 11,
    Bytes = 12,
}

impl ScalarType {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Bool => "bool",
            Self::Int8 => "int8",
            Self::Int16 => "int16",
            Self::Int32 => "int32",
            Self::Int64 => "int64",
            Self::Uint8 => "uint8",
            Self::Uint16 => "uint16",
            Self::Uint32 => "uint32",
            Self::Uint64 => "uint64",
            Self::Float32 => "float32",
            Self::Float64 => "float64",
            Self::String => "string",
            Self::Bytes => "bytes",
        }
    }

    fn parse(value: &str) -> Option<Self> {
        Some(match value {
            "bool" => Self::Bool,
            "int8" => Self::Int8,
            "int16" => Self::Int16,
            "int32" => Self::Int32,
            "int64" => Self::Int64,
            "uint8" => Self::Uint8,
            "uint16" => Self::Uint16,
            "uint32" => Self::Uint32,
            "uint64" => Self::Uint64,
            "float32" => Self::Float32,
            "float64" => Self::Float64,
            "string" => Self::String,
            "bytes" => Self::Bytes,
            _ => return None,
        })
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FieldType {
    pub scalar: ScalarType,
    pub dimensions: Vec<Option<u32>>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Field {
    pub name: String,
    pub field_type: FieldType,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct MessageDefinition {
    pub name: String,
    pub fields: Vec<Field>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum DynamicValue {
    Bool(bool),
    Int8(i8),
    Int16(i16),
    Int32(i32),
    Int64(i64),
    Uint8(u8),
    Uint16(u16),
    Uint32(u32),
    Uint64(u64),
    Float32(f32),
    Float64(f64),
    String(String),
    Bytes(Vec<u8>),
    Array(Vec<DynamicValue>),
}

#[derive(Clone, Debug, PartialEq)]
pub struct DynamicMessage {
    schema: MessageDefinition,
    values: Vec<Option<DynamicValue>>,
}

#[repr(u32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ErrorCode {
    IoError = 0,
    InvalidFileExtension = 1,
    InvalidMessageName = 2,
    SyntaxError = 3,
    UnknownType = 4,
    DuplicateField = 5,
    InvalidArrayExtent = 6,
    InvalidUtf8 = 7,
    InternalError = 8,
    InvalidMessagePack = 9,
    UnknownField = 10,
    FieldUnset = 11,
    TypeMismatch = 12,
    DimensionMismatch = 13,
}

#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FfiStatus {
    Success = 0,
    ParseError = 1,
    InvalidArgument = 2,
}

#[repr(u32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DynamicValueKind {
    Bool = 0,
    Int8 = 1,
    Int16 = 2,
    Int32 = 3,
    Int64 = 4,
    Uint8 = 5,
    Uint16 = 6,
    Uint32 = 7,
    Uint64 = 8,
    Float32 = 9,
    Float64 = 10,
    String = 11,
    Bytes = 12,
    Array = 13,
}

impl ErrorCode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::IoError => "io_error",
            Self::InvalidFileExtension => "invalid_file_extension",
            Self::InvalidMessageName => "invalid_message_name",
            Self::SyntaxError => "syntax_error",
            Self::UnknownType => "unknown_type",
            Self::DuplicateField => "duplicate_field",
            Self::InvalidArrayExtent => "invalid_array_extent",
            Self::InvalidUtf8 => "invalid_utf8",
            Self::InternalError => "internal_error",
            Self::InvalidMessagePack => "invalid_message_pack",
            Self::UnknownField => "unknown_field",
            Self::FieldUnset => "field_unset",
            Self::TypeMismatch => "type_mismatch",
            Self::DimensionMismatch => "dimension_mismatch",
        }
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ParseError {
    pub code: ErrorCode,
    pub source_name: String,
    pub line: Option<u32>,
    pub column: Option<u32>,
    pub message: String,
}

impl ParseError {
    fn located(
        code: ErrorCode,
        source_name: &str,
        line: u32,
        column: usize,
        message: impl Into<String>,
    ) -> Self {
        Self {
            code,
            source_name: source_name.to_owned(),
            line: Some(line),
            column: Some(u32::try_from(column).unwrap_or(u32::MAX)),
            message: message.into(),
        }
    }

    fn unlocated(code: ErrorCode, source_name: &str, message: impl Into<String>) -> Self {
        Self {
            code,
            source_name: source_name.to_owned(),
            line: None,
            column: None,
            message: message.into(),
        }
    }
}

impl fmt::Display for ParseError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        if !self.source_name.is_empty() {
            write!(formatter, "{}", self.source_name)?;
            if let Some(line) = self.line {
                write!(formatter, ":{line}")?;
                if let Some(column) = self.column {
                    write!(formatter, ":{column}")?;
                }
            }
            write!(formatter, ": ")?;
        }
        formatter.write_str(&self.message)
    }
}

impl std::error::Error for ParseError {}

#[derive(Clone, Copy)]
enum NumericValue {
    Bool(bool),
    Signed(i64),
    Unsigned(u64),
    Float(f64),
}

impl NumericValue {
    fn as_bool(self) -> bool {
        match self {
            Self::Bool(value) => value,
            Self::Signed(value) => value != 0,
            Self::Unsigned(value) => value != 0,
            Self::Float(value) => value != 0.0,
        }
    }

    fn as_i64(self) -> i64 {
        match self {
            Self::Bool(value) => i64::from(value),
            Self::Signed(value) => value,
            Self::Unsigned(value) => value as i64,
            Self::Float(value) => value as i64,
        }
    }

    fn as_u64(self) -> u64 {
        match self {
            Self::Bool(value) => u64::from(value),
            Self::Signed(value) => value as u64,
            Self::Unsigned(value) => value,
            Self::Float(value) => value as u64,
        }
    }

    fn as_f64(self) -> f64 {
        match self {
            Self::Bool(value) => u8::from(value) as f64,
            Self::Signed(value) => value as f64,
            Self::Unsigned(value) => value as f64,
            Self::Float(value) => value,
        }
    }
}

impl DynamicValue {
    fn numeric(&self) -> Option<NumericValue> {
        Some(match self {
            Self::Bool(value) => NumericValue::Bool(*value),
            Self::Int8(value) => NumericValue::Signed(i64::from(*value)),
            Self::Int16(value) => NumericValue::Signed(i64::from(*value)),
            Self::Int32(value) => NumericValue::Signed(i64::from(*value)),
            Self::Int64(value) => NumericValue::Signed(*value),
            Self::Uint8(value) => NumericValue::Unsigned(u64::from(*value)),
            Self::Uint16(value) => NumericValue::Unsigned(u64::from(*value)),
            Self::Uint32(value) => NumericValue::Unsigned(u64::from(*value)),
            Self::Uint64(value) => NumericValue::Unsigned(*value),
            Self::Float32(value) => NumericValue::Float(f64::from(*value)),
            Self::Float64(value) => NumericValue::Float(*value),
            Self::String(_) | Self::Bytes(_) | Self::Array(_) => return None,
        })
    }

    pub fn kind_name(&self) -> &'static str {
        match self {
            Self::Bool(_) => "bool",
            Self::Int8(_) => "int8",
            Self::Int16(_) => "int16",
            Self::Int32(_) => "int32",
            Self::Int64(_) => "int64",
            Self::Uint8(_) => "uint8",
            Self::Uint16(_) => "uint16",
            Self::Uint32(_) => "uint32",
            Self::Uint64(_) => "uint64",
            Self::Float32(_) => "float32",
            Self::Float64(_) => "float64",
            Self::String(_) => "string",
            Self::Bytes(_) => "bytes",
            Self::Array(_) => "array",
        }
    }

    pub fn kind(&self) -> DynamicValueKind {
        match self {
            Self::Bool(_) => DynamicValueKind::Bool,
            Self::Int8(_) => DynamicValueKind::Int8,
            Self::Int16(_) => DynamicValueKind::Int16,
            Self::Int32(_) => DynamicValueKind::Int32,
            Self::Int64(_) => DynamicValueKind::Int64,
            Self::Uint8(_) => DynamicValueKind::Uint8,
            Self::Uint16(_) => DynamicValueKind::Uint16,
            Self::Uint32(_) => DynamicValueKind::Uint32,
            Self::Uint64(_) => DynamicValueKind::Uint64,
            Self::Float32(_) => DynamicValueKind::Float32,
            Self::Float64(_) => DynamicValueKind::Float64,
            Self::String(_) => DynamicValueKind::String,
            Self::Bytes(_) => DynamicValueKind::Bytes,
            Self::Array(_) => DynamicValueKind::Array,
        }
    }
}

fn value_error(schema_name: &str, code: ErrorCode, message: impl Into<String>) -> ParseError {
    ParseError::unlocated(code, schema_name, message)
}

fn coerce_scalar(
    value: DynamicValue,
    scalar: ScalarType,
    schema_name: &str,
) -> Result<DynamicValue, ParseError> {
    match scalar {
        ScalarType::String => match value {
            DynamicValue::String(value) => Ok(DynamicValue::String(value)),
            other => Err(value_error(
                schema_name,
                ErrorCode::TypeMismatch,
                format!("cannot convert {} to string", other.kind_name()),
            )),
        },
        ScalarType::Bytes => match value {
            DynamicValue::Bytes(value) => Ok(DynamicValue::Bytes(value)),
            other => Err(value_error(
                schema_name,
                ErrorCode::TypeMismatch,
                format!("cannot convert {} to bytes", other.kind_name()),
            )),
        },
        _ => {
            let Some(number) = value.numeric() else {
                return Err(value_error(
                    schema_name,
                    ErrorCode::TypeMismatch,
                    format!(
                        "cannot convert {} to {}",
                        value.kind_name(),
                        scalar.as_str()
                    ),
                ));
            };
            if matches!(number, NumericValue::Float(value) if !value.is_finite()) {
                return Err(value_error(
                    schema_name,
                    ErrorCode::TypeMismatch,
                    "floating-point values must be finite",
                ));
            }
            Ok(match scalar {
                ScalarType::Bool => DynamicValue::Bool(number.as_bool()),
                ScalarType::Int8 => DynamicValue::Int8(number.as_i64() as i8),
                ScalarType::Int16 => DynamicValue::Int16(number.as_i64() as i16),
                ScalarType::Int32 => DynamicValue::Int32(number.as_i64() as i32),
                ScalarType::Int64 => DynamicValue::Int64(number.as_i64()),
                ScalarType::Uint8 => DynamicValue::Uint8(number.as_u64() as u8),
                ScalarType::Uint16 => DynamicValue::Uint16(number.as_u64() as u16),
                ScalarType::Uint32 => DynamicValue::Uint32(number.as_u64() as u32),
                ScalarType::Uint64 => DynamicValue::Uint64(number.as_u64()),
                ScalarType::Float32 => DynamicValue::Float32(number.as_f64() as f32),
                ScalarType::Float64 => DynamicValue::Float64(number.as_f64()),
                ScalarType::String | ScalarType::Bytes => unreachable!(),
            })
        }
    }
}

fn coerce_value(
    value: DynamicValue,
    field_type: &FieldType,
    dimension_index: usize,
    schema_name: &str,
) -> Result<DynamicValue, ParseError> {
    let Some(dimension) = field_type.dimensions.get(dimension_index) else {
        return coerce_scalar(value, field_type.scalar, schema_name);
    };
    let DynamicValue::Array(values) = value else {
        return Err(value_error(
            schema_name,
            ErrorCode::TypeMismatch,
            format!("expected array at dimension {}", dimension_index + 1),
        ));
    };
    if let Some(expected) = dimension {
        if values.len() != *expected as usize {
            return Err(value_error(
                schema_name,
                ErrorCode::DimensionMismatch,
                format!(
                    "array dimension {} requires length {}, got {}",
                    dimension_index + 1,
                    expected,
                    values.len()
                ),
            ));
        }
    }
    values
        .into_iter()
        .map(|value| coerce_value(value, field_type, dimension_index + 1, schema_name))
        .collect::<Result<Vec<_>, _>>()
        .map(DynamicValue::Array)
}

fn dynamic_from_msgpack(value: rmpv::Value, schema_name: &str) -> Result<DynamicValue, ParseError> {
    match value {
        rmpv::Value::Boolean(value) => Ok(DynamicValue::Bool(value)),
        rmpv::Value::Integer(value) => value
            .as_i64()
            .map(DynamicValue::Int64)
            .or_else(|| value.as_u64().map(DynamicValue::Uint64))
            .ok_or_else(|| {
                value_error(
                    schema_name,
                    ErrorCode::InvalidMessagePack,
                    "MessagePack integer is outside the supported range",
                )
            }),
        rmpv::Value::F32(value) => Ok(DynamicValue::Float32(value)),
        rmpv::Value::F64(value) => Ok(DynamicValue::Float64(value)),
        rmpv::Value::String(value) => value
            .as_str()
            .map(|value| DynamicValue::String(value.to_owned()))
            .ok_or_else(|| {
                value_error(
                    schema_name,
                    ErrorCode::InvalidUtf8,
                    "MessagePack string must be valid UTF-8",
                )
            }),
        rmpv::Value::Binary(value) => Ok(DynamicValue::Bytes(value)),
        rmpv::Value::Array(values) => values
            .into_iter()
            .map(|value| dynamic_from_msgpack(value, schema_name))
            .collect::<Result<Vec<_>, _>>()
            .map(DynamicValue::Array),
        other => Err(value_error(
            schema_name,
            ErrorCode::TypeMismatch,
            format!("unsupported MessagePack value {other:?}"),
        )),
    }
}

fn dynamic_to_msgpack(value: &DynamicValue) -> rmpv::Value {
    match value {
        DynamicValue::Bool(value) => rmpv::Value::Boolean(*value),
        DynamicValue::Int8(value) => rmpv::Value::from(*value),
        DynamicValue::Int16(value) => rmpv::Value::from(*value),
        DynamicValue::Int32(value) => rmpv::Value::from(*value),
        DynamicValue::Int64(value) => rmpv::Value::from(*value),
        DynamicValue::Uint8(value) => rmpv::Value::from(*value),
        DynamicValue::Uint16(value) => rmpv::Value::from(*value),
        DynamicValue::Uint32(value) => rmpv::Value::from(*value),
        DynamicValue::Uint64(value) => rmpv::Value::from(*value),
        DynamicValue::Float32(value) => rmpv::Value::F32(*value),
        DynamicValue::Float64(value) => rmpv::Value::F64(*value),
        DynamicValue::String(value) => rmpv::Value::from(value.clone()),
        DynamicValue::Bytes(value) => rmpv::Value::Binary(value.clone()),
        DynamicValue::Array(values) => {
            rmpv::Value::Array(values.iter().map(dynamic_to_msgpack).collect())
        }
    }
}

impl MessageDefinition {
    fn field_index(&self, name: &str) -> Option<usize> {
        self.fields.iter().position(|field| field.name == name)
    }

    pub fn has_field(&self, name: &str) -> bool {
        self.field_index(name).is_some()
    }

    pub fn new_message(&self) -> DynamicMessage {
        DynamicMessage {
            schema: self.clone(),
            values: vec![None; self.fields.len()],
        }
    }

    pub fn decode_msgpack(&self, payload: &[u8]) -> Result<DynamicMessage, ParseError> {
        let mut cursor = Cursor::new(payload);
        let root = rmpv::decode::read_value(&mut cursor).map_err(|error| {
            value_error(
                &self.name,
                ErrorCode::InvalidMessagePack,
                format!("unable to decode MessagePack: {error}"),
            )
        })?;
        if cursor.position() != payload.len() as u64 {
            return Err(value_error(
                &self.name,
                ErrorCode::InvalidMessagePack,
                "trailing bytes after MessagePack value",
            ));
        }
        let rmpv::Value::Map(entries) = root else {
            return Err(value_error(
                &self.name,
                ErrorCode::TypeMismatch,
                "message root must be a MessagePack map",
            ));
        };

        let mut message = self.new_message();
        let mut seen = HashSet::new();
        for (key, value) in entries {
            let rmpv::Value::String(key) = key else {
                return Err(value_error(
                    &self.name,
                    ErrorCode::TypeMismatch,
                    "message field names must be strings",
                ));
            };
            let Some(key) = key.as_str() else {
                return Err(value_error(
                    &self.name,
                    ErrorCode::InvalidUtf8,
                    "message field name must be valid UTF-8",
                ));
            };
            if !seen.insert(key.to_owned()) {
                return Err(value_error(
                    &self.name,
                    ErrorCode::DuplicateField,
                    format!("duplicate field '{key}'"),
                ));
            }
            if self.has_field(key) {
                message.set(key, dynamic_from_msgpack(value, &self.name)?)?;
            }
        }
        message.validate()?;
        Ok(message)
    }
}

impl DynamicMessage {
    pub fn schema(&self) -> &MessageDefinition {
        &self.schema
    }

    pub fn has_field(&self, name: &str) -> bool {
        self.schema.has_field(name)
    }

    pub fn is_set(&self, name: &str) -> bool {
        self.schema
            .field_index(name)
            .and_then(|index| self.values.get(index))
            .is_some_and(Option::is_some)
    }

    pub fn get(&self, name: &str) -> Option<&DynamicValue> {
        self.schema
            .field_index(name)
            .and_then(|index| self.values.get(index))
            .and_then(Option::as_ref)
    }

    pub fn set(&mut self, name: &str, value: DynamicValue) -> Result<(), ParseError> {
        let Some(index) = self.schema.field_index(name) else {
            return Err(value_error(
                &self.schema.name,
                ErrorCode::UnknownField,
                format!("unknown field '{name}'"),
            ));
        };
        let value = coerce_value(
            value,
            &self.schema.fields[index].field_type,
            0,
            &self.schema.name,
        )?;
        self.values[index] = Some(value);
        Ok(())
    }

    pub fn validate(&self) -> Result<(), ParseError> {
        for (field, value) in self.schema.fields.iter().zip(&self.values) {
            if value.is_none() {
                return Err(value_error(
                    &self.schema.name,
                    ErrorCode::FieldUnset,
                    format!("field '{}' is not set", field.name),
                ));
            }
        }
        Ok(())
    }

    pub fn encode_msgpack(&self) -> Result<Vec<u8>, ParseError> {
        self.validate()?;
        let entries = self
            .schema
            .fields
            .iter()
            .zip(&self.values)
            .map(|(field, value)| {
                (
                    rmpv::Value::from(field.name.clone()),
                    dynamic_to_msgpack(value.as_ref().expect("validated field")),
                )
            })
            .collect();
        let mut payload = Vec::new();
        rmpv::encode::write_value(&mut payload, &rmpv::Value::Map(entries)).map_err(|error| {
            value_error(
                &self.schema.name,
                ErrorCode::InternalError,
                format!("unable to encode MessagePack: {error}"),
            )
        })?;
        Ok(payload)
    }

    fn field_and_value(&self, name: &str) -> Result<(&Field, &DynamicValue), ParseError> {
        let Some(index) = self.schema.field_index(name) else {
            return Err(value_error(
                &self.schema.name,
                ErrorCode::UnknownField,
                format!("unknown field '{name}'"),
            ));
        };
        let Some(value) = self.values[index].as_ref() else {
            return Err(value_error(
                &self.schema.name,
                ErrorCode::FieldUnset,
                format!("field '{name}' is not set"),
            ));
        };
        Ok((&self.schema.fields[index], value))
    }

    fn array_value_at_path<'a>(
        mut value: &'a DynamicValue,
        path: &[usize],
        schema_name: &str,
    ) -> Result<&'a DynamicValue, ParseError> {
        for index in path {
            let DynamicValue::Array(values) = value else {
                return Err(value_error(
                    schema_name,
                    ErrorCode::TypeMismatch,
                    "value is not an array",
                ));
            };
            value = values.get(*index).ok_or_else(|| {
                value_error(
                    schema_name,
                    ErrorCode::DimensionMismatch,
                    format!("array index {index} is out of range"),
                )
            })?;
        }
        Ok(value)
    }

    fn array_value_at_path_mut<'a>(
        mut value: &'a mut DynamicValue,
        path: &[usize],
        schema_name: &str,
    ) -> Result<&'a mut DynamicValue, ParseError> {
        for index in path {
            let DynamicValue::Array(values) = value else {
                return Err(value_error(
                    schema_name,
                    ErrorCode::TypeMismatch,
                    "value is not an array",
                ));
            };
            value = values.get_mut(*index).ok_or_else(|| {
                value_error(
                    schema_name,
                    ErrorCode::DimensionMismatch,
                    format!("array index {index} is out of range"),
                )
            })?;
        }
        Ok(value)
    }

    pub fn get_at_path(&self, name: &str, path: &[usize]) -> Result<&DynamicValue, ParseError> {
        let (_, value) = self.field_and_value(name)?;
        Self::array_value_at_path(value, path, &self.schema.name)
    }

    pub fn set_array_element(
        &mut self,
        name: &str,
        path: &[usize],
        index: usize,
        value: DynamicValue,
    ) -> Result<(), ParseError> {
        let Some(field_index) = self.schema.field_index(name) else {
            return Err(value_error(
                &self.schema.name,
                ErrorCode::UnknownField,
                format!("unknown field '{name}'"),
            ));
        };
        let field_type = &self.schema.fields[field_index].field_type;
        if path.len() >= field_type.dimensions.len() {
            return Err(value_error(
                &self.schema.name,
                ErrorCode::TypeMismatch,
                "value is not an array",
            ));
        }
        let value = coerce_value(value, field_type, path.len() + 1, &self.schema.name)?;
        let schema_name = self.schema.name.clone();
        let root = self.values[field_index].as_mut().ok_or_else(|| {
            value_error(
                &schema_name,
                ErrorCode::FieldUnset,
                format!("field '{name}' is not set"),
            )
        })?;
        let DynamicValue::Array(values) = Self::array_value_at_path_mut(root, path, &schema_name)?
        else {
            return Err(value_error(
                &schema_name,
                ErrorCode::TypeMismatch,
                "value is not an array",
            ));
        };
        let Some(target) = values.get_mut(index) else {
            return Err(value_error(
                &schema_name,
                ErrorCode::DimensionMismatch,
                format!("array index {index} is out of range"),
            ));
        };
        *target = value;
        Ok(())
    }

    pub fn append_array_element(
        &mut self,
        name: &str,
        path: &[usize],
        value: DynamicValue,
    ) -> Result<(), ParseError> {
        let Some(field_index) = self.schema.field_index(name) else {
            return Err(value_error(
                &self.schema.name,
                ErrorCode::UnknownField,
                format!("unknown field '{name}'"),
            ));
        };
        let field_type = &self.schema.fields[field_index].field_type;
        if field_type.dimensions.get(path.len()) != Some(&None) {
            return Err(value_error(
                &self.schema.name,
                ErrorCode::DimensionMismatch,
                "cannot change the length of a fixed array dimension",
            ));
        }
        let value = coerce_value(value, field_type, path.len() + 1, &self.schema.name)?;
        let schema_name = self.schema.name.clone();
        let root = self.values[field_index].as_mut().ok_or_else(|| {
            value_error(
                &schema_name,
                ErrorCode::FieldUnset,
                format!("field '{name}' is not set"),
            )
        })?;
        let DynamicValue::Array(values) = Self::array_value_at_path_mut(root, path, &schema_name)?
        else {
            return Err(value_error(
                &schema_name,
                ErrorCode::TypeMismatch,
                "value is not an array",
            ));
        };
        values.push(value);
        Ok(())
    }

    pub fn remove_array_element(
        &mut self,
        name: &str,
        path: &[usize],
        index: usize,
    ) -> Result<DynamicValue, ParseError> {
        let Some(field_index) = self.schema.field_index(name) else {
            return Err(value_error(
                &self.schema.name,
                ErrorCode::UnknownField,
                format!("unknown field '{name}'"),
            ));
        };
        let field_type = &self.schema.fields[field_index].field_type;
        if field_type.dimensions.get(path.len()) != Some(&None) {
            return Err(value_error(
                &self.schema.name,
                ErrorCode::DimensionMismatch,
                "cannot change the length of a fixed array dimension",
            ));
        }
        let schema_name = self.schema.name.clone();
        let root = self.values[field_index].as_mut().ok_or_else(|| {
            value_error(
                &schema_name,
                ErrorCode::FieldUnset,
                format!("field '{name}' is not set"),
            )
        })?;
        let DynamicValue::Array(values) = Self::array_value_at_path_mut(root, path, &schema_name)?
        else {
            return Err(value_error(
                &schema_name,
                ErrorCode::TypeMismatch,
                "value is not an array",
            ));
        };
        if index >= values.len() {
            return Err(value_error(
                &schema_name,
                ErrorCode::DimensionMismatch,
                format!("array index {index} is out of range"),
            ));
        }
        Ok(values.remove(index))
    }
}

fn is_identifier(value: &str) -> bool {
    let mut bytes = value.bytes();
    let Some(first) = bytes.next() else {
        return false;
    };
    if !(first == b'_' || first.is_ascii_alphabetic()) {
        return false;
    }
    bytes.all(|byte| byte == b'_' || byte.is_ascii_alphanumeric())
}

fn parse_type(
    token: &str,
    source_name: &str,
    line: u32,
    column: usize,
) -> Result<FieldType, ParseError> {
    let first_bracket = token.find('[').unwrap_or(token.len());
    let scalar_name = &token[..first_bracket];
    if scalar_name.is_empty() {
        return Err(ParseError::located(
            ErrorCode::SyntaxError,
            source_name,
            line,
            column,
            "missing scalar type",
        ));
    }
    let Some(scalar) = ScalarType::parse(scalar_name) else {
        return Err(ParseError::located(
            ErrorCode::UnknownType,
            source_name,
            line,
            column,
            format!("unknown type '{scalar_name}'"),
        ));
    };

    let bytes = token.as_bytes();
    let mut dimensions = Vec::new();
    let mut cursor = first_bracket;
    while cursor < bytes.len() {
        if bytes[cursor] != b'[' {
            return Err(ParseError::located(
                ErrorCode::SyntaxError,
                source_name,
                line,
                column + cursor,
                "expected '[' in array declaration",
            ));
        }
        let Some(relative_close) = bytes[cursor + 1..].iter().position(|byte| *byte == b']') else {
            return Err(ParseError::located(
                ErrorCode::SyntaxError,
                source_name,
                line,
                column + cursor,
                "unterminated array dimension",
            ));
        };
        let close = cursor + 1 + relative_close;
        let extent = &token[cursor + 1..close];
        if extent.is_empty() {
            dimensions.push(None);
        } else {
            let parsed = extent.parse::<u32>().ok().filter(|value| *value > 0);
            let Some(parsed) = parsed else {
                return Err(ParseError::located(
                    ErrorCode::InvalidArrayExtent,
                    source_name,
                    line,
                    column + cursor + 1,
                    "array extent must be an integer in the range [1, 4294967295]",
                ));
            };
            dimensions.push(Some(parsed));
        }
        cursor = close + 1;
    }

    Ok(FieldType { scalar, dimensions })
}

fn parse_document(
    source: &str,
    message_name: &str,
    source_name: &str,
) -> Result<MessageDefinition, ParseError> {
    if !is_identifier(message_name) {
        return Err(ParseError::unlocated(
            ErrorCode::InvalidMessageName,
            source_name,
            "message name must match [A-Za-z_][A-Za-z0-9_]*",
        ));
    }

    let mut fields = Vec::new();
    for (line_index, original_line) in source.split('\n').enumerate() {
        let line_number = u32::try_from(line_index + 1).map_err(|_| {
            ParseError::unlocated(
                ErrorCode::SyntaxError,
                source_name,
                "source contains too many lines",
            )
        })?;
        let line = original_line
            .split_once('#')
            .map_or(original_line, |pair| pair.0);
        let bytes = line.as_bytes();
        let mut cursor = bytes
            .iter()
            .position(|byte| !byte.is_ascii_whitespace())
            .unwrap_or(bytes.len());
        if cursor == bytes.len() {
            continue;
        }

        let type_start = cursor;
        while cursor < bytes.len() && !bytes[cursor].is_ascii_whitespace() {
            cursor += 1;
        }
        let type_token = &line[type_start..cursor];
        if cursor == bytes.len() {
            return Err(ParseError::located(
                ErrorCode::SyntaxError,
                source_name,
                line_number,
                cursor + 1,
                "missing field name",
            ));
        }
        while cursor < bytes.len() && bytes[cursor].is_ascii_whitespace() {
            cursor += 1;
        }
        let name_start = cursor;
        while cursor < bytes.len() && !bytes[cursor].is_ascii_whitespace() {
            cursor += 1;
        }
        let field_name = &line[name_start..cursor];
        if !is_identifier(field_name) {
            return Err(ParseError::located(
                ErrorCode::SyntaxError,
                source_name,
                line_number,
                name_start + 1,
                "field name must match [A-Za-z_][A-Za-z0-9_]*",
            ));
        }
        while cursor < bytes.len() && bytes[cursor].is_ascii_whitespace() {
            cursor += 1;
        }
        if cursor != bytes.len() {
            return Err(ParseError::located(
                ErrorCode::SyntaxError,
                source_name,
                line_number,
                cursor + 1,
                "unexpected token after field name",
            ));
        }
        if fields.iter().any(|field: &Field| field.name == field_name) {
            return Err(ParseError::located(
                ErrorCode::DuplicateField,
                source_name,
                line_number,
                name_start + 1,
                format!("duplicate field '{field_name}'"),
            ));
        }
        fields.push(Field {
            name: field_name.to_owned(),
            field_type: parse_type(type_token, source_name, line_number, type_start + 1)?,
        });
    }

    Ok(MessageDefinition {
        name: message_name.to_owned(),
        fields,
    })
}

pub fn parse_text(source: &str, message_name: &str) -> Result<MessageDefinition, ParseError> {
    parse_document(source, message_name, message_name)
}

pub fn parse_file(path: &Path) -> Result<MessageDefinition, ParseError> {
    let source_name = path.to_string_lossy().into_owned();
    if path.extension().and_then(|value| value.to_str()) != Some("idl") {
        return Err(ParseError::unlocated(
            ErrorCode::InvalidFileExtension,
            &source_name,
            "IDL file must use the .idl extension",
        ));
    }
    let Some(message_name) = path.file_stem().and_then(|value| value.to_str()) else {
        return Err(ParseError::unlocated(
            ErrorCode::InvalidMessageName,
            &source_name,
            "message filename must be valid UTF-8",
        ));
    };
    let bytes = fs::read(path).map_err(|_| {
        ParseError::unlocated(ErrorCode::IoError, &source_name, "unable to read IDL file")
    })?;
    let source = str::from_utf8(&bytes).map_err(|_| {
        ParseError::unlocated(
            ErrorCode::InvalidUtf8,
            &source_name,
            "IDL source must be valid UTF-8",
        )
    })?;
    parse_document(source, message_name, &source_name)
}

#[repr(C)]
/// A borrowed byte view. The data remains valid until its owning schema or
/// error handle is freed.
pub struct ByteSlice {
    pub data: *const u8,
    pub len: usize,
}

/// Opaque parsed-schema handle owned by the C caller.
pub struct FfiSchema(MessageDefinition);
/// Opaque parse-error handle owned by the C caller.
pub struct FfiError(ParseError);
/// Opaque dynamic-message handle owned by the C caller.
pub struct FfiMessage(DynamicMessage);
/// Opaque dynamic-value handle owned by the C caller.
pub struct FfiValue(DynamicValue);
/// Opaque encoded-byte buffer owned by the C caller.
pub struct FfiBytes(Vec<u8>);

fn byte_slice(value: &str) -> ByteSlice {
    ByteSlice {
        data: value.as_ptr(),
        len: value.len(),
    }
}

unsafe fn input_str<'a>(data: *const u8, len: usize) -> Result<&'a str, ParseError> {
    let bytes = unsafe { input_bytes(data, len) }?;
    str::from_utf8(bytes).map_err(|_| {
        ParseError::unlocated(ErrorCode::InvalidUtf8, "ffi", "input must be valid UTF-8")
    })
}

unsafe fn input_bytes<'a>(data: *const u8, len: usize) -> Result<&'a [u8], ParseError> {
    if data.is_null() && len != 0 {
        return Err(ParseError::unlocated(
            ErrorCode::InternalError,
            "ffi",
            "null input pointer",
        ));
    }
    let bytes = if len == 0 {
        &[]
    } else {
        // SAFETY: The caller promises that data points to len readable bytes.
        unsafe { slice::from_raw_parts(data, len) }
    };
    Ok(bytes)
}

fn store_result(
    result: Result<MessageDefinition, ParseError>,
    out_schema: *mut *mut FfiSchema,
    out_error: *mut *mut FfiError,
) -> FfiStatus {
    match result {
        Ok(schema) => {
            // SAFETY: Validated by the public FFI entry points.
            unsafe { *out_schema = Box::into_raw(Box::new(FfiSchema(schema))) };
            FfiStatus::Success
        }
        Err(error) => {
            // SAFETY: Validated by the public FFI entry points.
            unsafe { *out_error = Box::into_raw(Box::new(FfiError(error))) };
            FfiStatus::ParseError
        }
    }
}

fn store_owned_result<T>(
    result: Result<T, ParseError>,
    out_value: *mut *mut T,
    out_error: *mut *mut FfiError,
) -> FfiStatus {
    match result {
        Ok(value) => {
            // SAFETY: Validated by the public FFI entry point.
            unsafe { *out_value = Box::into_raw(Box::new(value)) };
            FfiStatus::Success
        }
        Err(error) => {
            // SAFETY: Validated by the public FFI entry point.
            unsafe { *out_error = Box::into_raw(Box::new(FfiError(error))) };
            FfiStatus::ParseError
        }
    }
}

fn store_status(result: Result<(), ParseError>, out_error: *mut *mut FfiError) -> FfiStatus {
    match result {
        Ok(()) => FfiStatus::Success,
        Err(error) => {
            // SAFETY: Validated by the public FFI entry point.
            unsafe { *out_error = Box::into_raw(Box::new(FfiError(error))) };
            FfiStatus::ParseError
        }
    }
}

#[no_mangle]
/// Parse UTF-8 IDL source. Inputs are length-delimited and need not be
/// null-terminated. On success, out_schema must be freed with
/// fan_robot_idl_schema_free. On parse failure, out_error must be freed with
/// fan_robot_idl_error_free.
pub unsafe extern "C" fn fan_robot_idl_parse_text(
    source: *const u8,
    source_len: usize,
    message_name: *const u8,
    message_name_len: usize,
    out_schema: *mut *mut FfiSchema,
    out_error: *mut *mut FfiError,
) -> FfiStatus {
    if out_schema.is_null() || out_error.is_null() {
        return FfiStatus::InvalidArgument;
    }
    // SAFETY: Output pointers were validated above.
    unsafe {
        *out_schema = std::ptr::null_mut();
        *out_error = std::ptr::null_mut();
    }
    let result = std::panic::catch_unwind(|| {
        let source = unsafe { input_str(source, source_len) }?;
        let message_name = unsafe { input_str(message_name, message_name_len) }?;
        parse_text(source, message_name)
    })
    .unwrap_or_else(|_| {
        Err(ParseError::unlocated(
            ErrorCode::InternalError,
            "ffi",
            "Rust parser panicked",
        ))
    });
    store_result(result, out_schema, out_error)
}

#[no_mangle]
/// Parse the .idl file at a length-delimited UTF-8 path. Output ownership is
/// identical to fan_robot_idl_parse_text.
pub unsafe extern "C" fn fan_robot_idl_parse_file(
    path: *const u8,
    path_len: usize,
    out_schema: *mut *mut FfiSchema,
    out_error: *mut *mut FfiError,
) -> FfiStatus {
    if out_schema.is_null() || out_error.is_null() {
        return FfiStatus::InvalidArgument;
    }
    // SAFETY: Output pointers were validated above.
    unsafe {
        *out_schema = std::ptr::null_mut();
        *out_error = std::ptr::null_mut();
    }
    let result = std::panic::catch_unwind(|| {
        let path = unsafe { input_str(path, path_len) }?;
        parse_file(Path::new(path))
    })
    .unwrap_or_else(|_| {
        Err(ParseError::unlocated(
            ErrorCode::InternalError,
            "ffi",
            "Rust parser panicked",
        ))
    });
    store_result(result, out_schema, out_error)
}

#[no_mangle]
/// Release a schema handle. A null pointer is accepted.
pub unsafe extern "C" fn fan_robot_idl_schema_free(schema: *mut FfiSchema) {
    if !schema.is_null() {
        // SAFETY: The pointer was allocated by Box::into_raw in this library.
        drop(unsafe { Box::from_raw(schema) });
    }
}

#[no_mangle]
/// Release an error handle. A null pointer is accepted.
pub unsafe extern "C" fn fan_robot_idl_error_free(error: *mut FfiError) {
    if !error.is_null() {
        // SAFETY: The pointer was allocated by Box::into_raw in this library.
        drop(unsafe { Box::from_raw(error) });
    }
}

#[no_mangle]
/// Return the message name as a view borrowed from schema.
pub unsafe extern "C" fn fan_robot_idl_schema_name(schema: *const FfiSchema) -> ByteSlice {
    schema.as_ref().map_or(
        ByteSlice {
            data: std::ptr::null(),
            len: 0,
        },
        |schema| byte_slice(&schema.0.name),
    )
}

#[no_mangle]
/// Return the number of declared fields.
pub unsafe extern "C" fn fan_robot_idl_schema_field_count(schema: *const FfiSchema) -> usize {
    schema.as_ref().map_or(0, |schema| schema.0.fields.len())
}

#[no_mangle]
/// Return a field name as a view borrowed from schema.
pub unsafe extern "C" fn fan_robot_idl_schema_field_name(
    schema: *const FfiSchema,
    field_index: usize,
) -> ByteSlice {
    schema
        .as_ref()
        .and_then(|schema| schema.0.fields.get(field_index))
        .map_or(
            ByteSlice {
                data: std::ptr::null(),
                len: 0,
            },
            |field| byte_slice(&field.name),
        )
}

#[no_mangle]
/// Write a field's scalar type to out_scalar. Returns 1 on success and 0 for
/// an invalid handle, index, or output pointer.
pub unsafe extern "C" fn fan_robot_idl_schema_field_scalar(
    schema: *const FfiSchema,
    field_index: usize,
    out_scalar: *mut ScalarType,
) -> u8 {
    if out_scalar.is_null() {
        return 0;
    }
    let Some(field) = schema
        .as_ref()
        .and_then(|schema| schema.0.fields.get(field_index))
    else {
        return 0;
    };
    // SAFETY: The output pointer was validated above.
    unsafe { *out_scalar = field.field_type.scalar };
    1
}

#[no_mangle]
/// Return the number of array dimensions on a field.
pub unsafe extern "C" fn fan_robot_idl_schema_field_dimension_count(
    schema: *const FfiSchema,
    field_index: usize,
) -> usize {
    schema
        .as_ref()
        .and_then(|schema| schema.0.fields.get(field_index))
        .map_or(0, |field| field.field_type.dimensions.len())
}

#[no_mangle]
/// Write one array dimension. out_variable is 1 for [] and 0 for [N]. Returns
/// 1 on success and 0 for invalid arguments.
pub unsafe extern "C" fn fan_robot_idl_schema_field_dimension(
    schema: *const FfiSchema,
    field_index: usize,
    dimension_index: usize,
    out_variable: *mut u8,
    out_extent: *mut u32,
) -> u8 {
    if out_variable.is_null() || out_extent.is_null() {
        return 0;
    }
    let Some(dimension) = schema
        .as_ref()
        .and_then(|schema| schema.0.fields.get(field_index))
        .and_then(|field| field.field_type.dimensions.get(dimension_index))
    else {
        return 0;
    };
    // SAFETY: Output pointers were validated above.
    unsafe {
        *out_variable = u8::from(dimension.is_none());
        *out_extent = dimension.unwrap_or(0);
    }
    1
}

#[no_mangle]
/// Return 1 when the schema declares name, otherwise 0.
pub unsafe extern "C" fn fan_robot_idl_schema_has_field(
    schema: *const FfiSchema,
    name: *const u8,
    name_len: usize,
) -> u8 {
    let Some(schema) = schema.as_ref() else {
        return 0;
    };
    let Ok(name) = (unsafe { input_str(name, name_len) }) else {
        return 0;
    };
    u8::from(schema.0.has_field(name))
}

#[no_mangle]
/// Create an empty dynamic message bound to schema.
pub unsafe extern "C" fn fan_robot_idl_message_new(
    schema: *const FfiSchema,
    out_message: *mut *mut FfiMessage,
) -> FfiStatus {
    if out_message.is_null() {
        return FfiStatus::InvalidArgument;
    }
    unsafe { *out_message = std::ptr::null_mut() };
    let Some(schema) = schema.as_ref() else {
        return FfiStatus::InvalidArgument;
    };
    unsafe { *out_message = Box::into_raw(Box::new(FfiMessage(schema.0.new_message()))) };
    FfiStatus::Success
}

#[no_mangle]
/// Decode a MessagePack map using schema. Unknown fields are discarded.
pub unsafe extern "C" fn fan_robot_idl_message_decode_msgpack(
    schema: *const FfiSchema,
    payload: *const u8,
    payload_len: usize,
    out_message: *mut *mut FfiMessage,
    out_error: *mut *mut FfiError,
) -> FfiStatus {
    if schema.is_null() || out_message.is_null() || out_error.is_null() {
        return FfiStatus::InvalidArgument;
    }
    unsafe {
        *out_message = std::ptr::null_mut();
        *out_error = std::ptr::null_mut();
    }
    let result = std::panic::catch_unwind(|| {
        let payload = unsafe { input_bytes(payload, payload_len) }?;
        Ok(FfiMessage(unsafe { &*schema }.0.decode_msgpack(payload)?))
    })
    .unwrap_or_else(|_| {
        Err(value_error(
            "ffi",
            ErrorCode::InternalError,
            "Rust decoder panicked",
        ))
    });
    store_owned_result(result, out_message, out_error)
}

#[no_mangle]
/// Release a dynamic-message handle. A null pointer is accepted.
pub unsafe extern "C" fn fan_robot_idl_message_free(message: *mut FfiMessage) {
    if !message.is_null() {
        drop(unsafe { Box::from_raw(message) });
    }
}

#[no_mangle]
/// Return 1 when the bound schema declares name, otherwise 0.
pub unsafe extern "C" fn fan_robot_idl_message_has_field(
    message: *const FfiMessage,
    name: *const u8,
    name_len: usize,
) -> u8 {
    let Some(message) = message.as_ref() else {
        return 0;
    };
    let Ok(name) = (unsafe { input_str(name, name_len) }) else {
        return 0;
    };
    u8::from(message.0.has_field(name))
}

#[no_mangle]
/// Return 1 when name currently has a value, otherwise 0.
pub unsafe extern "C" fn fan_robot_idl_message_is_set(
    message: *const FfiMessage,
    name: *const u8,
    name_len: usize,
) -> u8 {
    let Some(message) = message.as_ref() else {
        return 0;
    };
    let Ok(name) = (unsafe { input_str(name, name_len) }) else {
        return 0;
    };
    u8::from(message.0.is_set(name))
}

#[no_mangle]
/// Set a field from a dynamic value. The value is copied and converted to the
/// field's declared IDL type.
pub unsafe extern "C" fn fan_robot_idl_message_set(
    message: *mut FfiMessage,
    name: *const u8,
    name_len: usize,
    value: *const FfiValue,
    out_error: *mut *mut FfiError,
) -> FfiStatus {
    if message.is_null() || value.is_null() || out_error.is_null() {
        return FfiStatus::InvalidArgument;
    }
    unsafe { *out_error = std::ptr::null_mut() };
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let name = unsafe { input_str(name, name_len) }?;
        unsafe { &mut *message }
            .0
            .set(name, unsafe { &*value }.0.clone())
    }))
    .unwrap_or_else(|_| {
        Err(value_error(
            "ffi",
            ErrorCode::InternalError,
            "Rust message setter panicked",
        ))
    });
    store_status(result, out_error)
}

#[no_mangle]
/// Copy a field into a newly allocated dynamic-value handle.
pub unsafe extern "C" fn fan_robot_idl_message_get(
    message: *const FfiMessage,
    name: *const u8,
    name_len: usize,
    out_value: *mut *mut FfiValue,
    out_error: *mut *mut FfiError,
) -> FfiStatus {
    if message.is_null() || out_value.is_null() || out_error.is_null() {
        return FfiStatus::InvalidArgument;
    }
    unsafe {
        *out_value = std::ptr::null_mut();
        *out_error = std::ptr::null_mut();
    }
    let result = std::panic::catch_unwind(|| {
        let name = unsafe { input_str(name, name_len) }?;
        let message = unsafe { &*message };
        if !message.0.has_field(name) {
            return Err(value_error(
                message.0.schema().name.as_str(),
                ErrorCode::UnknownField,
                format!("unknown field '{name}'"),
            ));
        }
        message.0.get(name).cloned().map(FfiValue).ok_or_else(|| {
            value_error(
                message.0.schema().name.as_str(),
                ErrorCode::FieldUnset,
                format!("field '{name}' is not set"),
            )
        })
    })
    .unwrap_or_else(|_| {
        Err(value_error(
            "ffi",
            ErrorCode::InternalError,
            "Rust message getter panicked",
        ))
    });
    store_owned_result(result, out_value, out_error)
}

#[no_mangle]
/// Validate that every declared field is set.
pub unsafe extern "C" fn fan_robot_idl_message_validate(
    message: *const FfiMessage,
    out_error: *mut *mut FfiError,
) -> FfiStatus {
    if message.is_null() || out_error.is_null() {
        return FfiStatus::InvalidArgument;
    }
    unsafe { *out_error = std::ptr::null_mut() };
    store_status(unsafe { &*message }.0.validate(), out_error)
}

#[no_mangle]
/// Encode a complete dynamic message as a MessagePack map.
pub unsafe extern "C" fn fan_robot_idl_message_encode_msgpack(
    message: *const FfiMessage,
    out_bytes: *mut *mut FfiBytes,
    out_error: *mut *mut FfiError,
) -> FfiStatus {
    if message.is_null() || out_bytes.is_null() || out_error.is_null() {
        return FfiStatus::InvalidArgument;
    }
    unsafe {
        *out_bytes = std::ptr::null_mut();
        *out_error = std::ptr::null_mut();
    }
    let result = std::panic::catch_unwind(|| unsafe { &*message }.0.encode_msgpack().map(FfiBytes))
        .unwrap_or_else(|_| {
            Err(value_error(
                "ffi",
                ErrorCode::InternalError,
                "Rust encoder panicked",
            ))
        });
    store_owned_result(result, out_bytes, out_error)
}

#[no_mangle]
/// Return an encoded-byte view borrowed from bytes.
pub unsafe extern "C" fn fan_robot_idl_bytes_view(bytes: *const FfiBytes) -> ByteSlice {
    bytes.as_ref().map_or(
        ByteSlice {
            data: std::ptr::null(),
            len: 0,
        },
        |bytes| ByteSlice {
            data: bytes.0.as_ptr(),
            len: bytes.0.len(),
        },
    )
}

#[no_mangle]
/// Release an encoded-byte handle. A null pointer is accepted.
pub unsafe extern "C" fn fan_robot_idl_bytes_free(bytes: *mut FfiBytes) {
    if !bytes.is_null() {
        drop(unsafe { Box::from_raw(bytes) });
    }
}

#[no_mangle]
pub extern "C" fn fan_robot_idl_value_new_bool(value: u8) -> *mut FfiValue {
    Box::into_raw(Box::new(FfiValue(DynamicValue::Bool(value != 0))))
}

#[no_mangle]
pub extern "C" fn fan_robot_idl_value_new_i64(value: i64) -> *mut FfiValue {
    Box::into_raw(Box::new(FfiValue(DynamicValue::Int64(value))))
}

#[no_mangle]
pub extern "C" fn fan_robot_idl_value_new_u64(value: u64) -> *mut FfiValue {
    Box::into_raw(Box::new(FfiValue(DynamicValue::Uint64(value))))
}

#[no_mangle]
pub extern "C" fn fan_robot_idl_value_new_f64(value: f64) -> *mut FfiValue {
    Box::into_raw(Box::new(FfiValue(DynamicValue::Float64(value))))
}

#[no_mangle]
/// Create a string value, or return null when input is invalid UTF-8.
pub unsafe extern "C" fn fan_robot_idl_value_new_string(
    data: *const u8,
    len: usize,
) -> *mut FfiValue {
    let Ok(value) = (unsafe { input_str(data, len) }) else {
        return std::ptr::null_mut();
    };
    Box::into_raw(Box::new(FfiValue(DynamicValue::String(value.to_owned()))))
}

#[no_mangle]
/// Create a byte-string value, or return null for an invalid pointer.
pub unsafe extern "C" fn fan_robot_idl_value_new_bytes(
    data: *const u8,
    len: usize,
) -> *mut FfiValue {
    let Ok(value) = (unsafe { input_bytes(data, len) }) else {
        return std::ptr::null_mut();
    };
    Box::into_raw(Box::new(FfiValue(DynamicValue::Bytes(value.to_vec()))))
}

#[no_mangle]
pub extern "C" fn fan_robot_idl_value_new_array() -> *mut FfiValue {
    Box::into_raw(Box::new(FfiValue(DynamicValue::Array(Vec::new()))))
}

#[no_mangle]
/// Release a dynamic-value handle. A null pointer is accepted.
pub unsafe extern "C" fn fan_robot_idl_value_free(value: *mut FfiValue) {
    if !value.is_null() {
        drop(unsafe { Box::from_raw(value) });
    }
}

#[no_mangle]
/// Write the exact stored value kind. Returns 1 on success.
pub unsafe extern "C" fn fan_robot_idl_value_get_kind(
    value: *const FfiValue,
    out_kind: *mut DynamicValueKind,
) -> u8 {
    if out_kind.is_null() {
        return 0;
    }
    let Some(value) = value.as_ref() else {
        return 0;
    };
    unsafe { *out_kind = value.0.kind() };
    1
}

#[no_mangle]
/// Convert a numeric value to bool using C-style zero/nonzero semantics.
pub unsafe extern "C" fn fan_robot_idl_value_as_bool(
    value: *const FfiValue,
    out_value: *mut u8,
) -> u8 {
    if out_value.is_null() {
        return 0;
    }
    let Some(number) = value.as_ref().and_then(|value| value.0.numeric()) else {
        return 0;
    };
    unsafe { *out_value = u8::from(number.as_bool()) };
    1
}

#[no_mangle]
/// Convert a numeric value to int64 using C-style numeric casts.
pub unsafe extern "C" fn fan_robot_idl_value_as_i64(
    value: *const FfiValue,
    out_value: *mut i64,
) -> u8 {
    if out_value.is_null() {
        return 0;
    }
    let Some(number) = value.as_ref().and_then(|value| value.0.numeric()) else {
        return 0;
    };
    unsafe { *out_value = number.as_i64() };
    1
}

#[no_mangle]
/// Convert a numeric value to uint64 using C-style numeric casts.
pub unsafe extern "C" fn fan_robot_idl_value_as_u64(
    value: *const FfiValue,
    out_value: *mut u64,
) -> u8 {
    if out_value.is_null() {
        return 0;
    }
    let Some(number) = value.as_ref().and_then(|value| value.0.numeric()) else {
        return 0;
    };
    unsafe { *out_value = number.as_u64() };
    1
}

#[no_mangle]
/// Convert a numeric value to float64 using C-style numeric casts.
pub unsafe extern "C" fn fan_robot_idl_value_as_f64(
    value: *const FfiValue,
    out_value: *mut f64,
) -> u8 {
    if out_value.is_null() {
        return 0;
    }
    let Some(number) = value.as_ref().and_then(|value| value.0.numeric()) else {
        return 0;
    };
    unsafe { *out_value = number.as_f64() };
    1
}

#[no_mangle]
/// Return a string or byte-string view borrowed from value.
pub unsafe extern "C" fn fan_robot_idl_value_bytes_view(value: *const FfiValue) -> ByteSlice {
    value.as_ref().map_or(
        ByteSlice {
            data: std::ptr::null(),
            len: 0,
        },
        |value| match &value.0 {
            DynamicValue::String(value) => byte_slice(value),
            DynamicValue::Bytes(value) => ByteSlice {
                data: value.as_ptr(),
                len: value.len(),
            },
            _ => ByteSlice {
                data: std::ptr::null(),
                len: 0,
            },
        },
    )
}

#[no_mangle]
/// Return an array's element count, or 0 for a non-array value.
pub unsafe extern "C" fn fan_robot_idl_value_array_len(value: *const FfiValue) -> usize {
    match value.as_ref().map(|value| &value.0) {
        Some(DynamicValue::Array(values)) => values.len(),
        _ => 0,
    }
}

#[no_mangle]
/// Copy an array element into a new owned value handle.
pub unsafe extern "C" fn fan_robot_idl_value_array_get(
    value: *const FfiValue,
    index: usize,
) -> *mut FfiValue {
    let Some(DynamicValue::Array(values)) = value.as_ref().map(|value| &value.0) else {
        return std::ptr::null_mut();
    };
    values
        .get(index)
        .cloned()
        .map_or(std::ptr::null_mut(), |value| {
            Box::into_raw(Box::new(FfiValue(value)))
        })
}

#[no_mangle]
/// Append a copied element to an array value. Returns 1 on success.
pub unsafe extern "C" fn fan_robot_idl_value_array_push(
    array: *mut FfiValue,
    element: *const FfiValue,
) -> u8 {
    let (Some(array), Some(element)) = (array.as_mut(), element.as_ref()) else {
        return 0;
    };
    let DynamicValue::Array(values) = &mut array.0 else {
        return 0;
    };
    values.push(element.0.clone());
    1
}

#[no_mangle]
/// Replace an array element with a copied value. Returns 1 on success.
pub unsafe extern "C" fn fan_robot_idl_value_array_set(
    array: *mut FfiValue,
    index: usize,
    element: *const FfiValue,
) -> u8 {
    let (Some(array), Some(element)) = (array.as_mut(), element.as_ref()) else {
        return 0;
    };
    let DynamicValue::Array(values) = &mut array.0 else {
        return 0;
    };
    let Some(target) = values.get_mut(index) else {
        return 0;
    };
    *target = element.0.clone();
    1
}

#[no_mangle]
/// Remove an array element. Returns 1 on success.
pub unsafe extern "C" fn fan_robot_idl_value_array_remove(
    array: *mut FfiValue,
    index: usize,
) -> u8 {
    let Some(array) = array.as_mut() else {
        return 0;
    };
    let DynamicValue::Array(values) = &mut array.0 else {
        return 0;
    };
    if index >= values.len() {
        return 0;
    }
    values.remove(index);
    1
}

#[no_mangle]
/// Return the structured error code.
pub unsafe extern "C" fn fan_robot_idl_error_get_code(error: *const FfiError) -> ErrorCode {
    error
        .as_ref()
        .map_or(ErrorCode::InternalError, |error| error.0.code)
}

#[no_mangle]
/// Return the error source name as a view borrowed from error.
pub unsafe extern "C" fn fan_robot_idl_error_source_name(error: *const FfiError) -> ByteSlice {
    error.as_ref().map_or(
        ByteSlice {
            data: std::ptr::null(),
            len: 0,
        },
        |error| byte_slice(&error.0.source_name),
    )
}

#[no_mangle]
/// Return the error message as a view borrowed from error.
pub unsafe extern "C" fn fan_robot_idl_error_message(error: *const FfiError) -> ByteSlice {
    error.as_ref().map_or(
        ByteSlice {
            data: std::ptr::null(),
            len: 0,
        },
        |error| byte_slice(&error.0.message),
    )
}

#[no_mangle]
/// Return the 1-based error line, or 0 when unavailable.
pub unsafe extern "C" fn fan_robot_idl_error_line(error: *const FfiError) -> u32 {
    error.as_ref().and_then(|error| error.0.line).unwrap_or(0)
}

#[no_mangle]
/// Return the 1-based error column, or 0 when unavailable.
pub unsafe extern "C" fn fan_robot_idl_error_column(error: *const FfiError) -> u32 {
    error.as_ref().and_then(|error| error.0.column).unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_scalars_and_arrays() {
        let schema = parse_text(
            "uint64 sequence\nfloat32[3][3] matrix\nbytes[] packets\n",
            "Sample",
        )
        .unwrap();
        assert_eq!(schema.name, "Sample");
        assert_eq!(schema.fields.len(), 3);
        assert_eq!(schema.fields[1].field_type.scalar, ScalarType::Float32);
        assert_eq!(
            schema.fields[1].field_type.dimensions,
            vec![Some(3), Some(3)]
        );
        assert_eq!(schema.fields[2].field_type.dimensions, vec![None]);
    }

    #[test]
    fn rejects_duplicate_fields() {
        let error = parse_text("uint8 value\nuint8 value\n", "Duplicate").unwrap_err();
        assert_eq!(error.code, ErrorCode::DuplicateField);
        assert_eq!(error.line, Some(2));
        assert_eq!(error.column, Some(7));
    }

    #[test]
    fn rejects_zero_array_extent() {
        let error = parse_text("float32[0] values\n", "Bad").unwrap_err();
        assert_eq!(error.code, ErrorCode::InvalidArrayExtent);
    }

    #[test]
    fn dynamic_message_coerces_values_and_round_trips() {
        let schema = parse_text(
            "uint8 small\nint32 count\nfloat32[2][] samples\nbool active\nstring label\n",
            "Dynamic",
        )
        .unwrap();
        let mut message = schema.new_message();
        message.set("small", DynamicValue::Uint64(300)).unwrap();
        message.set("count", DynamicValue::Float64(12.8)).unwrap();
        message
            .set(
                "samples",
                DynamicValue::Array(vec![
                    DynamicValue::Array(vec![DynamicValue::Float64(1.25)]),
                    DynamicValue::Array(vec![DynamicValue::Int32(2), DynamicValue::Float64(3.5)]),
                ]),
            )
            .unwrap();
        message.set("active", DynamicValue::Int32(-1)).unwrap();
        message
            .set("label", DynamicValue::String("robot".to_owned()))
            .unwrap();

        assert_eq!(message.get("small"), Some(&DynamicValue::Uint8(44)));
        assert_eq!(message.get("count"), Some(&DynamicValue::Int32(12)));
        assert_eq!(message.get("active"), Some(&DynamicValue::Bool(true)));

        let payload = message.encode_msgpack().unwrap();
        let decoded = schema.decode_msgpack(&payload).unwrap();
        assert_eq!(decoded, message);
    }

    #[test]
    fn dynamic_message_discards_unknown_fields() {
        let schema = parse_text("uint64 sequence\n", "Known").unwrap();
        let input = rmpv::Value::Map(vec![
            (rmpv::Value::from("sequence"), rmpv::Value::from(7)),
            (rmpv::Value::from("future"), rmpv::Value::from(99)),
        ]);
        let mut payload = Vec::new();
        rmpv::encode::write_value(&mut payload, &input).unwrap();

        let message = schema.decode_msgpack(&payload).unwrap();
        assert!(!message.has_field("future"));
        let encoded = message.encode_msgpack().unwrap();
        let output = rmpv::decode::read_value(&mut Cursor::new(encoded)).unwrap();
        let rmpv::Value::Map(fields) = output else {
            panic!("encoded message is not a map");
        };
        assert_eq!(fields.len(), 1);
        assert_eq!(fields[0].0.as_str(), Some("sequence"));
    }

    #[test]
    fn dynamic_array_supports_ragged_mutation() {
        let schema = parse_text("float32[2][] samples\n", "Ragged").unwrap();
        let mut message = schema.new_message();
        message
            .set(
                "samples",
                DynamicValue::Array(vec![
                    DynamicValue::Array(vec![]),
                    DynamicValue::Array(vec![DynamicValue::Float64(1.0)]),
                ]),
            )
            .unwrap();

        message
            .append_array_element("samples", &[0], DynamicValue::Int32(2))
            .unwrap();
        message
            .append_array_element("samples", &[1], DynamicValue::Float64(3.0))
            .unwrap();
        assert_eq!(
            message.get_at_path("samples", &[0, 0]).unwrap(),
            &DynamicValue::Float32(2.0)
        );
        assert_eq!(
            message.get_at_path("samples", &[1, 1]).unwrap(),
            &DynamicValue::Float32(3.0)
        );
        assert!(message
            .append_array_element("samples", &[], DynamicValue::Array(vec![]))
            .is_err());
    }

    #[test]
    fn encoding_rejects_unset_fields() {
        let schema = parse_text("uint64 sequence\nbool valid\n", "Incomplete").unwrap();
        let mut message = schema.new_message();
        message.set("sequence", DynamicValue::Uint64(1)).unwrap();

        let error = message.encode_msgpack().unwrap_err();
        assert_eq!(error.code, ErrorCode::FieldUnset);
    }

    #[test]
    fn dynamic_message_rejects_non_finite_floats() {
        let schema = parse_text("float64 value\n", "Finite").unwrap();
        let mut message = schema.new_message();

        let error = message
            .set("value", DynamicValue::Float64(f64::NAN))
            .unwrap_err();
        assert_eq!(error.code, ErrorCode::TypeMismatch);
    }
}
