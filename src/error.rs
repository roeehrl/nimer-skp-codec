//! Structured bilingual error types for `.skp` container decoding, tessellation,
//! extraction, export, and writing.

use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Structured error code identifying the failure class.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ErrorCode {
    InvalidHeader,
    TruncatedData,
    EncryptedContainer,
    UnsupportedVersion,
    CorruptContainer,
    CrcMismatch,
    ZipError,
    CfbError,
    ArchiveError,
    InvalidGeometry,
    SizeLimitExceeded,
    NotFound,
    SerializationError,
    IoError,
}

/// Bilingual error payload suitable for CLI `--json` output and WebAssembly callers.
#[derive(Debug, Clone, Error, Serialize, Deserialize)]
#[error("{message_en} ({message_he})")]
pub struct SkpError {
    pub code: ErrorCode,
    pub message_he: String,
    pub message_en: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub detail: Option<String>,
}

impl SkpError {
    pub fn new(
        code: ErrorCode,
        message_he: impl Into<String>,
        message_en: impl Into<String>,
    ) -> Self {
        Self {
            code,
            message_he: message_he.into(),
            message_en: message_en.into(),
            detail: None,
        }
    }

    pub fn with_detail(mut self, detail: impl Into<String>) -> Self {
        self.detail = Some(detail.into());
        self
    }

    pub fn invalid_header(detail: impl Into<String>) -> Self {
        Self::new(
            ErrorCode::InvalidHeader,
            "כותרת הקובץ אינה תקינה או לא מזוהה",
            "File header is invalid or unrecognized",
        )
        .with_detail(detail)
    }

    pub fn truncated(detail: impl Into<String>) -> Self {
        Self::new(
            ErrorCode::TruncatedData,
            "נתוני הקובץ קטועים או לא שלמים",
            "File data is truncated or incomplete",
        )
        .with_detail(detail)
    }

    pub fn encrypted(detail: impl Into<String>) -> Self {
        Self::new(
            ErrorCode::EncryptedContainer,
            "הקובץ מוצפן או מוגן בסיסמה ואינו נתמך",
            "File container appears encrypted or password-protected and is not supported",
        )
        .with_detail(detail)
    }

    pub fn unsupported_version(detail: impl Into<String>) -> Self {
        Self::new(
            ErrorCode::UnsupportedVersion,
            "גרסת פורמט הקובץ אינה נתמכת",
            "File format version is not supported",
        )
        .with_detail(detail)
    }

    pub fn corrupt(detail: impl Into<String>) -> Self {
        Self::new(
            ErrorCode::CorruptContainer,
            "מבנה הקובץ פגום ולא ניתן לקריאה",
            "File container structure is corrupt and cannot be read",
        )
        .with_detail(detail)
    }

    pub fn crc_mismatch(entry: impl Into<String>) -> Self {
        Self::new(
            ErrorCode::CrcMismatch,
            "בדיקת תקינות CRC32 נכשלה עבור רכיב במכולה",
            "CRC32 integrity check failed for a container entry",
        )
        .with_detail(entry)
    }

    pub fn size_limit(detail: impl Into<String>) -> Self {
        Self::new(
            ErrorCode::SizeLimitExceeded,
            "חריגה ממגבלת הגודל המותרת לקריאה בטוחה",
            "Input exceeded the configured safe size limit",
        )
        .with_detail(detail)
    }

    pub fn not_found(detail: impl Into<String>) -> Self {
        Self::new(
            ErrorCode::NotFound,
            "הרכיב המבוקש לא נמצא",
            "Requested item was not found",
        )
        .with_detail(detail)
    }

    pub fn invalid_geometry(detail: impl Into<String>) -> Self {
        Self::new(
            ErrorCode::InvalidGeometry,
            "נתוני הגיאומטריה אינם תקינים",
            "Geometry data is invalid",
        )
        .with_detail(detail)
    }

    pub fn to_json_string(&self) -> String {
        serde_json::to_string_pretty(self).unwrap_or_else(|_| {
            format!(
                r#"{{"code":"serialization_error","message_he":"שגיאת סריאליזציה","message_en":"{}"}}"#,
                self.message_en
            )
        })
    }
}

impl From<std::io::Error> for SkpError {
    fn from(err: std::io::Error) -> Self {
        Self::new(
            ErrorCode::IoError,
            "שגיאת קלט/פלט בקריאה או כתיבה של קובץ",
            "I/O error while reading or writing file",
        )
        .with_detail(err.to_string())
    }
}

impl From<serde_json::Error> for SkpError {
    fn from(err: serde_json::Error) -> Self {
        Self::new(
            ErrorCode::SerializationError,
            "שגיאה בפענוח או כתיבת JSON",
            "JSON parsing or serialization error",
        )
        .with_detail(err.to_string())
    }
}

pub type Result<T> = std::result::Result<T, SkpError>;
